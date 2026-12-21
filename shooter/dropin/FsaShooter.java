package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

/**
 * Self-contained, zero-dependency FTC flywheel controller:
 *   - Finite-Spectrum-Assignment (FSA) time-indexed dead-time predictor (dt-invariant: 20-120+ Hz)
 *   - Fast 50 ms raw battery voltage compensation on Feedforward ONLY (never divides PI)
 *   - Generalized dt-invariant HMM_Duration ball-impact detector (Poisson multi-stage Erlang +
 *     high-Hz bucketing) with causal DelayAligned_DuBall + early-overlap FSA stamping
 *   - 1.0 s decoupled mechanism-fault detector (belt slip / dead motor / high-R battery)
 *     with optional online (uBias + b0Hat) KeepFSA repair (OFF by default; enable via Config or button)
 *
 * 3-line OpMode usage:
 *   FsaShooter shooter = new FsaShooter(m1, m2, 28.0, FsaShooter.selectVoltageSensor(hardwareMap)).loadJson();
 *   // inside loop:
 *   shooter.setTargetRpm(1400);
 *   shooter.update();
 */
public class FsaShooter {
    public static final String DEFAULT_JSON_PATH = "/sdcard/FIRST/tunar/shooter_tunar.json";
    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double MIN_VOLTAGE = 8.0;
    private static final double MAX_VOLTAGE = 14.5;
    private static final long VOLTAGE_POLL_NS = 50_000_000L; // 50 ms raw poll, zero LPF
    private static final double VELOCITY_WRAP = 65536.0;
    private static final double WRAP_SKIP_THRESH = 28000.0;
    private static final double KV_REF = 0.00040;
    private static final int HIST_CAP = 256; // >2.0 s even at 120 Hz

    public enum Mode { OFF, VELOCITY, OPEN_LOOP }
    public enum MotorMask { BOTH, MOTOR1, MOTOR2 }

    /** All plant, controller, ball-detector, and fault-guard parameters. */
    public static class Config {
        // Plant & FSA gains (12 V-equivalent units: u = power * V / 12)
        public double kS = 0.15;
        public double kV = 0.00025;
        public double kP = 0.0018;
        public double kI = 0.0005;
        public double kQ = 0.00014;
        public double iZoneRpm = 30.0;
        public double deadTimeSec = 0.055;
        public double plantAccel = 3500.0;
        public double coastTauSec = 0.80;
        public double rpmFilterTauSec = 0.028;
        public double readyToleranceRpm = 25.0;
        public double readySettleSec = 0.040;
        public double maxRpm = 6000.0;

        // Generalized ball-impact & HMM parameters (auto-populated by ShooterTunar / BallTunar)
        public double noiseStdRpm = 14.5;
        /** Expected RPM drop per ball; <= 0 auto-estimates from plant inertia (0.024 * plantAccel). */
        public double expectedBallDropRpm = 0.0;
        /** Calibration RPM where expectedBallDropRpm was measured; <= 0 disables RPM scaling. */
        public double ballDropCalibRpm = 0.0;
        public double ballDurationSec = 0.080;

        // Feature switches
        public boolean ballDetectionEnabled = true;     // DEFAULT ON
        public boolean faultAutoRepairEnabled = false;  // DEFAULT OFF (warn via isFaultConfirmed)
        public double faultConfirmSec = 1.0;

        private String loadStatus = "defaults";

        public String loadStatus() { return loadStatus; }

        public static Config fromJson(String path) {
            return fromJson(new File(path != null ? path : DEFAULT_JSON_PATH));
        }

        public static Config fromJson(File file) {
            Config c = new Config();
            if (file == null || !file.exists()) {
                c.loadStatus = "missing (" + (file == null ? "null" : file.getPath()) + ") -> using defaults";
                return c;
            }
            try (BufferedReader br = new BufferedReader(
                    new InputStreamReader(new FileInputStream(file), StandardCharsets.UTF_8))) {
                StringBuilder sb = new StringBuilder();
                String line;
                while ((line = br.readLine()) != null) sb.append(line).append('\n');
                JSONObject j = new JSONObject(sb.toString());
                c.kS = j.optDouble("kS", c.kS);
                c.kV = j.optDouble("kV", c.kV);
                c.kP = j.optDouble("kP", c.kP);
                c.kI = j.optDouble("kI", c.kI);
                c.kQ = j.optDouble("kQ", c.kQ);
                c.iZoneRpm = j.optDouble("iZoneRpm", c.iZoneRpm);
                c.deadTimeSec = j.optDouble("deadTimeSec", c.deadTimeSec);
                c.plantAccel = j.optDouble("plantAccel", c.plantAccel);
                c.coastTauSec = j.optDouble("coastTauSec", c.coastTauSec);
                c.rpmFilterTauSec = j.optDouble("rpmFilterTauSec", c.rpmFilterTauSec);
                c.readyToleranceRpm = j.optDouble("readyToleranceRpm", c.readyToleranceRpm);
                c.readySettleSec = j.optDouble("readySettleSec", c.readySettleSec);
                c.maxRpm = j.optDouble("maxRpm", c.maxRpm);
                c.noiseStdRpm = j.optDouble("noiseStdRpm", c.noiseStdRpm);
                c.expectedBallDropRpm = j.optDouble("expectedBallDropRpm", c.expectedBallDropRpm);
                c.ballDropCalibRpm = j.optDouble("ballDropCalibRpm", c.ballDropCalibRpm);
                c.ballDurationSec = j.optDouble("ballDurationSec", c.ballDurationSec);
                c.ballDetectionEnabled = j.optBoolean("ballDetectionEnabled", c.ballDetectionEnabled);
                c.faultAutoRepairEnabled = j.optBoolean("faultAutoRepairEnabled", c.faultAutoRepairEnabled);
                c.faultConfirmSec = j.optDouble("faultConfirmSec", c.faultConfirmSec);
                c.loadStatus = "loaded " + file.getName();
            } catch (Exception e) {
                c.loadStatus = "parse error (" + e.getMessage() + ") -> using defaults";
            }
            return c;
        }

        public JSONObject toJson() {
            JSONObject j = new JSONObject();
            try {
                j.put("kS", kS);
                j.put("kV", kV);
                j.put("kP", kP);
                j.put("kI", kI);
                j.put("kQ", kQ);
                j.put("iZoneRpm", iZoneRpm);
                j.put("deadTimeSec", deadTimeSec);
                j.put("plantAccel", plantAccel);
                j.put("coastTauSec", coastTauSec);
                j.put("rpmFilterTauSec", rpmFilterTauSec);
                j.put("readyToleranceRpm", readyToleranceRpm);
                j.put("readySettleSec", readySettleSec);
                j.put("maxRpm", maxRpm);
                j.put("noiseStdRpm", noiseStdRpm);
                j.put("expectedBallDropRpm", expectedBallDropRpm);
                j.put("ballDropCalibRpm", ballDropCalibRpm);
                j.put("ballDurationSec", ballDurationSec);
                j.put("ballDetectionEnabled", ballDetectionEnabled);
                j.put("faultAutoRepairEnabled", faultAutoRepairEnabled);
                j.put("faultConfirmSec", faultConfirmSec);
            } catch (Exception ignored) { }
            return j;
        }

        /** Atomic JSON write via sibling .tmp + renameTo (with direct-write fallback). */
        public boolean saveJson(String path) {
            File target = new File(path != null ? path : DEFAULT_JSON_PATH);
            File parent = target.getParentFile();
            if (parent != null && !parent.exists() && !parent.mkdirs() && !parent.exists()) {
                return false;
            }
            String payload;
            try {
                payload = toJson().toString(2) + "\n";
            } catch (Exception e) {
                return false;
            }
            File tmp = new File(parent, target.getName() + ".tmp");
            if (writeUtf8(tmp, payload)) {
                if (tmp.renameTo(target)) return true;
                if (writeUtf8(target, payload)) {
                    if (!tmp.delete()) { /* best-effort cleanup */ }
                    return true;
                }
                return false;
            }
            return writeUtf8(target, payload);
        }

        private static boolean writeUtf8(File file, String content) {
            try (FileOutputStream fos = new FileOutputStream(file);
                 OutputStreamWriter w = new OutputStreamWriter(fos, StandardCharsets.UTF_8)) {
                w.write(content);
                w.flush();
                try { fos.getFD().sync(); } catch (Exception ignored) { }
                return true;
            } catch (Exception e) {
                return false;
            }
        }
    }

    // ---- Hardware
    private final DcMotorEx motor1;
    private final DcMotorEx motor2;       // null for 1-motor shooters
    private final DcMotorEx encoderMotor; // defaults to motor1; optional separate encoder port
    private final double ticksPerRev;
    private final VoltageSensor voltageSensor;
    private Iterable<VoltageSensor> voltageSensors;
    private double wheelPerEncoder = 1.0;
    private boolean encoderReversed = false;
    private Config cfg = new Config();

    // ---- Core state
    private Mode mode = Mode.OFF;
    private MotorMask motorMask = MotorMask.BOTH;
    private double targetRpm, openLoopPower, rpm, rawRpm, predictedRpm, power;
    private int ticks;
    private double lastWritten1 = Double.NaN, lastWritten2 = Double.NaN;
    private double batteryV = NOMINAL_VOLTAGE;
    private long lastVoltNs = 0L, lastNs = 0L;
    private double simClockSec = 0.0;
    private double integ, integTarget = Double.NaN, readyInBandSec, healthyInBandSec;
    private double sinceTargetChangeSec = 0.0, lastTargetForTransition = 0.0;
    private boolean reachedTargetOnce = false;

    // 16-bit REV Hub velocity wrap-around expander
    private int encPrevPos;
    private double encPrevSec = Double.NaN, encPosVel;

    // Time-indexed ring buffers (0 heap allocations per loop)
    private final double[] histU = new double[HIST_CAP];
    private final double[] obsU = new double[HIST_CAP];
    private final double[] histP = new double[HIST_CAP];
    private final double[] histDt = new double[HIST_CAP];
    private int histHead, histCount;

    // Generalized dt-invariant 10-state HMM_Duration (S0, B1..B4, R1..R2, F1..F3)
    private final double[] hmm = new double[10];
    private final double[] hmmPred = new double[10];
    private final double[] hmmLog = new double[10];
    private final double[] hmmMean = new double[10];
    private final double[] hmmVar = new double[10];
    private boolean detInit;
    private double kfW, kfP = 225.0, rEstVar = 210.25, dFaultEst = 315.0;
    private double pBall, pFault, pFaultRegime, ballCooldown, ballSustainedSec, faultTimerSec;
    private boolean ballArmed = true, justShot, faultConfirmed, manualFaultRepair;
    private boolean lastNonBall = true;
    private int shotCount;

    // High-Hz (<20 ms) HMM bucket accumulators + delay-aligned ball stamp state
    private double hmmAccDt, hmmAccRaw, hmmAccU, hmmAccP;
    private int hmmAccN;
    private boolean hmmAccFeeding;
    private double lastYDrop, lastHmmDt, lastDuRaw;

    // Filtered acceleration estimator (>=30 ms window) + KeepFSA (uBias, b0Hat) RLS accumulator
    private double accelStartRpm, accelAccDt, aFiltEst;
    private boolean accelWinInit;
    private double uBias, uBiasSmooth, b0Hat = 3500.0, pB0 = 1575.0 * 1575.0;
    private double rlsStartRaw, rlsStartFilt, rlsAccDt, rlsAccU, rlsMinP;
    private boolean rlsWinInit, rlsAllNonBall;
    private double delU, delP;

    /** Scans all VoltageSensors and picks the one with the highest finite voltage in (1.0, 20.0). */
    public static VoltageSensor selectVoltageSensor(HardwareMap hardwareMap) {
        if (hardwareMap == null) return null;
        return selectVoltageSensor(hardwareMap.voltageSensor);
    }

    /** Scans all VoltageSensors in an iterable and picks the highest finite voltage in (1.0, 20.0). */
    public static VoltageSensor selectVoltageSensor(Iterable<VoltageSensor> sensors) {
        if (sensors == null) return null;
        VoltageSensor best = null;
        VoltageSensor first = null;
        double bestV = Double.NaN;
        for (VoltageSensor s : sensors) {
            if (s == null) continue;
            if (first == null) first = s;
            double v = s.getVoltage();
            if (Double.isFinite(v) && v > 1.0 && v < 20.0 && (Double.isNaN(bestV) || v > bestV)) {
                bestV = v;
                best = s;
            }
        }
        return best != null ? best : first;
    }

    /** 1-motor constructor (automatically enforces RUN_WITHOUT_ENCODER + FLOAT). */
    public FsaShooter(DcMotorEx motor1, double ticksPerRev, VoltageSensor voltageSensor) {
        this(motor1, null, motor1, ticksPerRev, voltageSensor);
    }

    /** 2-motor constructor (automatically enforces RUN_WITHOUT_ENCODER + FLOAT). */
    public FsaShooter(DcMotorEx motor1, DcMotorEx motor2, double ticksPerRev, VoltageSensor voltageSensor) {
        this(motor1, motor2, motor1, ticksPerRev, voltageSensor);
    }

    /**
     * Full constructor with optional separate encoder port (e.g. encoder plugged into motor2 or a 3rd port).
     * Does NOT alter RunMode or ZeroPowerBehavior on a separate 3rd-port encoder motor.
     */
    public FsaShooter(DcMotorEx motor1, DcMotorEx motor2, DcMotorEx encoderMotor,
                      double ticksPerRev, VoltageSensor voltageSensor) {
        this.motor1 = motor1;
        this.motor2 = motor2;
        this.encoderMotor = (encoderMotor != null) ? encoderMotor : motor1;
        this.ticksPerRev = Math.max(1.0, ticksPerRev);
        this.voltageSensor = voltageSensor;
        if (motor1 != null) configureMotor(motor1);
        if (motor2 != null) configureMotor(motor2);
        resetController();
    }

    private static void configureMotor(DcMotorEx m) {
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // ---- Fluent configuration API
    public FsaShooter loadJson() { return loadJson(DEFAULT_JSON_PATH); }

    public FsaShooter loadJson(String path) {
        return setConfig(Config.fromJson(path));
    }

    /** Optionally scan all VoltageSensors every 50 ms (picks highest finite reading in (1, 20) V). */
    public FsaShooter setVoltageSensors(Iterable<VoltageSensor> sensors) {
        this.voltageSensors = sensors;
        this.lastVoltNs = 0L;
        return this;
    }

    /** Sets nominal battery voltage fallback (useful for off-robot testing when VoltageSensor is null). */
    public FsaShooter setNominalVoltage(double voltage) {
        if (Double.isFinite(voltage) && voltage > 1.0 && voltage < 20.0) {
            this.batteryV = voltage;
        }
        return this;
    }

    public FsaShooter setConfig(Config config) {
        this.cfg = (config != null) ? config : new Config();
        double b0Nom = Math.max(200.0, this.cfg.plantAccel);
        this.b0Hat = b0Nom;
        this.pB0 = Math.pow(0.45 * b0Nom, 2);
        this.dFaultEst = Math.max(180.0, 0.09 * b0Nom);
        this.rEstVar = Math.pow(Math.max(3.0, this.cfg.noiseStdRpm), 2);
        return this;
    }

    public FsaShooter setGains(double kS, double kV, double kP, double kI, double kQ,
                               double deadTimeSec, double plantAccel) {
        cfg.kS = kS; cfg.kV = kV; cfg.kP = kP; cfg.kI = kI; cfg.kQ = kQ;
        cfg.deadTimeSec = deadTimeSec; cfg.plantAccel = plantAccel;
        double b0Nom = Math.max(200.0, plantAccel);
        this.b0Hat = b0Nom;
        this.dFaultEst = Math.max(180.0, 0.09 * b0Nom);
        return this;
    }

    /** Optional ball-impact profile (from BallTunarOpMode); skip to use physics auto 0.024 * plantAccel. */
    public FsaShooter setBallProfile(double dropRpm, double durationSec) {
        return setBallProfile(dropRpm, durationSec, 0.0);
    }

    /** Optional ball-impact profile with calibration RPM for gentle target-RPM scaling. */
    public FsaShooter setBallProfile(double dropRpm, double durationSec, double calibRpm) {
        cfg.expectedBallDropRpm = Math.max(0.0, dropRpm);
        cfg.ballDurationSec = Range.clip(durationSec, 0.035, 0.250);
        cfg.ballDropCalibRpm = Math.max(0.0, calibRpm);
        return this;
    }

    public FsaShooter setDirections(boolean motor1Reverse, boolean motor2Reverse) {
        if (motor1 != null) {
            motor1.setDirection(motor1Reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (motor2 != null) {
            motor2.setDirection(motor2Reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        lastWritten1 = Double.NaN; lastWritten2 = Double.NaN;
        return this;
    }

    public FsaShooter setGearRatio(double wheelPerEncoder) {
        this.wheelPerEncoder = wheelPerEncoder > 0.0 ? wheelPerEncoder : 1.0;
        return this;
    }

    public FsaShooter setEncoderReversed(boolean reversed) {
        this.encoderReversed = reversed;
        return this;
    }

    public FsaShooter setBallDetectionEnabled(boolean enabled) {
        cfg.ballDetectionEnabled = enabled;
        return this;
    }

    public FsaShooter setFaultAutoRepairEnabled(boolean enabled) {
        cfg.faultAutoRepairEnabled = enabled;
        return this;
    }

    /** Driver-triggered override: engages KeepFSA (uBias + b0Hat) repair immediately. */
    public void enableFaultRepairNow() { manualFaultRepair = true; }
    public void disableFaultRepairNow() { manualFaultRepair = false; }

    public Config config() { return cfg; }
    public Config getConfig() { return cfg; }
    public String loadStatus() { return cfg.loadStatus(); }

    // ---- Commands
    public void setTargetRpm(double target) {
        targetRpm = Range.clip(target, 0.0, cfg.maxRpm);
        motorMask = MotorMask.BOTH;
        mode = targetRpm > 0.0 ? Mode.VELOCITY : Mode.OFF;
    }

    public void setOpenLoopPower(double p) { setOpenLoopPower(p, MotorMask.BOTH); }

    public void setOpenLoopPower(double p, MotorMask mask) {
        openLoopPower = Range.clip(p, -1.0, 1.0);
        motorMask = mask != null ? mask : MotorMask.BOTH;
        mode = Mode.OPEN_LOOP;
    }

    public void stop() {
        targetRpm = 0.0; openLoopPower = 0.0; motorMask = MotorMask.BOTH; mode = Mode.OFF;
        resetController();
        writePowers(0.0, 0.0, true);
    }

    public void resetController() {
        double b0Nom = Math.max(200.0, cfg.plantAccel);
        integ = 0.0; integTarget = Double.NaN; readyInBandSec = 0.0; healthyInBandSec = 0.0;
        histHead = 0; histCount = 0;
        detInit = false; pBall = 0.0; pFault = 0.0; pFaultRegime = 0.0;
        ballCooldown = 0.0; ballSustainedSec = 0.0; faultTimerSec = 0.0; ballArmed = true; justShot = false;
        faultConfirmed = false; lastNonBall = true;
        uBias = 0.0; uBiasSmooth = 0.0;
        b0Hat = b0Nom;
        pB0 = Math.pow(0.45 * b0Nom, 2);
        dFaultEst = Math.max(180.0, 0.09 * b0Nom);
        rEstVar = Math.pow(Math.max(3.0, cfg.noiseStdRpm), 2);
        lastYDrop = 0.0; lastHmmDt = 0.0; lastDuRaw = 0.0;
        reachedTargetOnce = false; sinceTargetChangeSec = 0.0; lastTargetForTransition = 0.0;
        resetHmmBucket();
        resetAccelAndRlsWindows();
        for (int i = 0; i < 10; i++) hmm[i] = 0.0;
        hmm[0] = 0.99; hmm[7] = 0.01;
    }

    private void resetHmmBucket() {
        hmmAccDt = 0.0; hmmAccRaw = 0.0; hmmAccU = 0.0; hmmAccP = 0.0;
        hmmAccN = 0; hmmAccFeeding = false;
    }

    private void resetAccelAndRlsWindows() {
        accelWinInit = false; accelAccDt = 0.0; aFiltEst = 0.0;
        rlsWinInit = false; rlsAccDt = 0.0; rlsAccU = 0.0; rlsMinP = 1.0; rlsAllNonBall = false;
    }

    // ---- Main update loop (call once per OpMode loop)
    public void update() { update(true); }

    /** Optional overload: pass feeding=true while feeder/indexer is pushing balls. */
    public void update(boolean feeding) {
        long now = System.nanoTime();
        double dt = lastNs == 0L ? 0.0 : Math.min(0.10, Math.max(0.0, (now - lastNs) * 1e-9));
        lastNs = now;
        pollVoltage(now);
        updateInternal(feeding, dt, now * 1e-9);
    }

    /** Deterministic-dt overload for off-robot simulation & unit tests. */
    public void update(boolean feeding, double dtSec) {
        double dt = Math.min(0.10, Math.max(0.0, dtSec));
        simClockSec += dt;
        pollVoltage((long) (simClockSec * 1e9));
        updateInternal(feeding, dt, simClockSec);
    }

    private void pollVoltage(long nowNs) {
        if (lastVoltNs != 0L && nowNs - lastVoltNs < VOLTAGE_POLL_NS) return;
        double bestV = Double.NaN;
        if (voltageSensors != null) {
            for (VoltageSensor s : voltageSensors) {
                if (s == null) continue;
                double v = s.getVoltage();
                if (Double.isFinite(v) && v > 1.0 && v < 20.0 && (Double.isNaN(bestV) || v > bestV)) {
                    bestV = v;
                }
            }
        } else if (voltageSensor != null) {
            double v = voltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 1.0 && v < 20.0) bestV = v;
        }
        if (!Double.isNaN(bestV)) batteryV = bestV;
        lastVoltNs = nowNs;
    }

    private void updateInternal(boolean feeding, double dt, double nowSec) {
        double vComp = Range.clip(batteryV, MIN_VOLTAGE, MAX_VOLTAGE);

        // 1. Encoder velocity (with conditional 16-bit REV Hub wrap expansion) + time-constant LPF
        double hubVel = encoderMotor != null ? encoderMotor.getVelocity() : 0.0;
        double velTicks = expandVelocity(hubVel, nowSec);
        rawRpm = (encoderReversed ? -1.0 : 1.0) * velTicks * 60.0 / ticksPerRev * wheelPerEncoder;
        if (cfg.rpmFilterTauSec > 0.0 && dt > 0.0 && dt < 0.10) {
            rpm += (dt / (cfg.rpmFilterTauSec + dt)) * (rawRpm - rpm);
        } else {
            rpm = rawRpm;
        }

        justShot = false;
        double out;
        if (mode == Mode.VELOCITY) {
            double b0Nom = Math.max(200.0, cfg.plantAccel);
            double singleNoiseFloor = Math.max(3.0, cfg.noiseStdRpm);

            // Track target transition & filtered acceleration over >= 30 ms window
            if (Math.abs(targetRpm - lastTargetForTransition) > 60.0) {
                sinceTargetChangeSec = 0.0;
                reachedTargetOnce = false;
                lastTargetForTransition = targetRpm;
            } else {
                sinceTargetChangeSec += dt;
            }
            if (!accelWinInit || dt <= 1e-4) {
                accelStartRpm = rpm; accelAccDt = 0.0; accelWinInit = true; aFiltEst = 0.0;
            } else {
                accelAccDt += dt;
                if (accelAccDt >= 0.030) {
                    double aInst = (rpm - accelStartRpm) / accelAccDt;
                    aFiltEst += 0.5 * (aInst - aFiltEst);
                    accelStartRpm = rpm;
                    accelAccDt = 0.0;
                }
            }

            double measErr = targetRpm - rpm;
            if (Math.abs(measErr) <= Math.max(60.0, 0.08 * targetRpm)) reachedTargetOnce = true;

            if (Double.isNaN(integTarget) || Math.abs(targetRpm - integTarget) > 120.0) integ = 0.0;
            integTarget = targetRpm;

            // 2. Centered delayed-observation lookup + bucketed HMM_Duration & fault detector
            lookupDelayedObs(cfg.deadTimeSec, dt);
            boolean spinupReady = reachedTargetOnce || (sinceTargetChangeSec >= 1.5 && aFiltEst < 0.15 * b0Nom);
            double uEffCmd = power * vComp / NOMINAL_VOLTAGE;
            boolean firedHmm = false;
            if (!detInit) {
                kfW = rawRpm;
                kfP = Math.pow(Math.max(4.0, cfg.noiseStdRpm), 2);
                detInit = true;
                pBall = 0.0;
                lastYDrop = 0.0;
                lastHmmDt = 0.0;
                lastDuRaw = 0.0;
                resetHmmBucket();
            } else if (dt > 1e-4) {
                hmmAccDt += dt;
                hmmAccRaw += rawRpm;
                hmmAccU += delU * dt;
                hmmAccP += delP * dt;
                hmmAccN++;
                hmmAccFeeding = hmmAccFeeding || feeding;
                if (hmmAccDt >= 0.021 || dt >= 0.020) {
                    double avgRaw = hmmAccRaw / hmmAccN;
                    double avgU = hmmAccU / Math.max(1e-6, hmmAccDt);
                    double avgP = hmmAccP / Math.max(1e-6, hmmAccDt);
                    double hmmDt = hmmAccDt;
                    int nSamp = hmmAccN;
                    boolean feedUse = hmmAccFeeding;
                    resetHmmBucket();
                    stepHmmAndFault(avgRaw, avgU, avgP, feedUse, spinupReady, measErr, uEffCmd, hmmDt, nSamp);
                    firedHmm = true;
                }
            }

            // Continuous healthy in-band tracking auto-clears faultConfirmed after 2.0 s
            boolean inBand = Math.abs(measErr) <= cfg.readyToleranceRpm;
            readyInBandSec = inBand ? Math.min(10.0, readyInBandSec + dt) : 0.0;
            if (inBand) {
                healthyInBandSec = Math.min(10.0, healthyInBandSec + dt);
                if (faultConfirmed && healthyInBandSec >= 2.0 && (!isFaultRepairActive() || uBiasSmooth < 0.02)) {
                    faultConfirmed = false;
                    faultTimerSec = 0.0;
                }
            } else {
                healthyInBandSec = 0.0;
            }

            // 3. Optional KeepFSA repair (only when confirmed AND enabled by config or driver button)
            boolean repairOn = isFaultRepairActive();
            double uBiasUse = repairOn ? uBiasSmooth : 0.0;
            double b0Use = repairOn ? b0Hat : b0Nom;

            // 4. Causal DelayAligned_DuBall stamp onto past histU slot(s) at age ~ deadTimeSec
            if (firedHmm) {
                lastDuRaw = (lastYDrop > 0.0)
                        ? (lastYDrop / (Math.max(100.0, b0Use) * Math.max(0.005, lastHmmDt)))
                        : 0.0;
                if (cfg.ballDetectionEnabled && pBall > 0.01 && lastDuRaw > 0.0 && histCount > 0) {
                    stampDelayedBall(pBall * lastDuRaw, dt, lastHmmDt);
                }
            }

            double iTerm = cfg.kI * integ;
            double distU = (iTerm * vComp / NOMINAL_VOLTAGE) + uBiasUse;
            predictedRpm = predictRpm(rpm, distU, b0Use);

            // 5. Feedforward (voltage-compensated) + FSA Quad-PI (never voltage-divided)
            double err = targetRpm - predictedRpm;
            double ff = (cfg.kS + cfg.kV * targetRpm + uBiasUse) * (NOMINAL_VOLTAGE / vComp);
            double gBoost = (repairOn && err > 0.0)
                    ? Math.min(1.65, Math.max(1.0, b0Nom / Math.max(200.0, b0Use))) : 1.0;
            double quad = cfg.kQ > 0.0 ? (cfg.kQ * gBoost) * err * Math.abs(err) : 0.0;
            out = Range.clip(ff + (cfg.kP * gBoost) * err + quad + iTerm, 0.0, 1.0);

            if (cfg.kI != 0.0 && Math.abs(measErr) < cfg.iZoneRpm
                    && !(out >= 1.0 && measErr > 0.0) && !(out <= 0.0 && measErr < 0.0)) {
                double lim = 0.10 / Math.abs(cfg.kI);
                integ = Range.clip(integ + measErr * dt, -lim, lim);
            }

            // 6. Push history with early-state future overlap ONLY in B1..B2 when deadTimeSec < tBall
            double uEff = out * vComp / NOMINAL_VOLTAGE;
            double uEq = cfg.kS + cfg.kV * rpm + distU;
            double uStored = uEff;
            if (cfg.ballDetectionEnabled && pBall > 0.01 && lastDuRaw > 0.0) {
                double tBall = Math.max(0.035, cfg.ballDurationSec);
                double overlap = Math.max(0.0, 1.0 - cfg.deadTimeSec / tBall);
                double wFut = 0.65 * overlap * (hmm[1] + 0.65 * hmm[2]);
                double excess = Math.max(0.0, uEff - uEq);
                double duFut = Math.min(excess, pBall * lastDuRaw);
                uStored = Math.max(0.0, uEff - wFut * duFut);
            }
            pushHistory(uStored, uEff, out, dt);

            // 7. Online (uBias + b0Hat) KeepFSA adaptation
            updateFaultRepairEstimator(delU, delP, lastNonBall, measErr, dt, b0Nom, singleNoiseFloor);
        } else if (mode == Mode.OPEN_LOOP) {
            clearInactiveState();
            out = openLoopPower;
        } else {
            clearInactiveState();
            out = 0.0;
        }

        power = out;
        double p1 = (mode == Mode.OPEN_LOOP && motorMask == MotorMask.MOTOR2) ? 0.0 : out;
        double p2 = (mode == Mode.OPEN_LOOP && motorMask == MotorMask.MOTOR1) ? 0.0 : out;
        writePowers(p1, p2, false);
    }

    private void clearInactiveState() {
        predictedRpm = rpm;
        integ = 0.0;
        integTarget = Double.NaN;
        readyInBandSec = 0.0;
        healthyInBandSec = 0.0;
        histCount = 0;
        histHead = 0;
        pBall = 0.0;
        lastTargetForTransition = 0.0;
        reachedTargetOnce = false;
        sinceTargetChangeSec = 0.0;
        detInit = false;
        ballCooldown = 0.0;
        ballSustainedSec = 0.0;
        faultTimerSec = 0.0;
        lastYDrop = 0.0;
        lastHmmDt = 0.0;
        lastDuRaw = 0.0;
        resetHmmBucket();
        resetAccelAndRlsWindows();
    }

    private double expandVelocity(double hubVel, double nowSec) {
        // Fast path ONLY when the encoder cannot physically reach 16-bit signed wrap (32,768 ticks/s)
        double maxPossibleTicksPerSec = (cfg.maxRpm / Math.max(0.05, wheelPerEncoder)) * ticksPerRev / 60.0;
        if (maxPossibleTicksPerSec < WRAP_SKIP_THRESH
                && Math.abs(hubVel) < WRAP_SKIP_THRESH && Math.abs(encPosVel) < WRAP_SKIP_THRESH) {
            encPosVel = hubVel;
            encPrevSec = Double.NaN;
            return hubVel;
        }
        int pos = encoderMotor != null ? encoderMotor.getCurrentPosition() : 0;
        ticks = pos;
        double el = nowSec - encPrevSec;
        if (Double.isNaN(el) || el < 0.0 || el > 0.25) {
            encPrevPos = pos;
            encPrevSec = nowSec;
            encPosVel = hubVel;
        } else if (el >= 0.050) {
            double rawPosVel = (pos - encPrevPos) / el;
            if (Math.abs(rawPosVel - encPosVel) > 0.5 * VELOCITY_WRAP) {
                encPosVel = rawPosVel;
            } else {
                encPosVel = 0.70 * rawPosVel + 0.30 * encPosVel;
            }
            encPrevPos = pos;
            encPrevSec = nowSec;
        }
        return hubVel + VELOCITY_WRAP * Math.round((encPosVel - hubVel) / VELOCITY_WRAP);
    }

    private void pushHistory(double uStore, double uObs, double pOut, double dt) {
        if (dt <= 0.0) return;
        histU[histHead] = uStore;
        obsU[histHead] = uObs;
        histP[histHead] = pOut;
        histDt[histHead] = dt;
        histHead = (histHead + 1) % HIST_CAP;
        if (histCount < HIST_CAP) histCount++;
    }

    /** Centered interval average of delayed commands over [dead - 0.5*dt, dead + 0.5*dt]. */
    private void lookupDelayedObs(double delaySec, double dt) {
        if (histCount == 0) {
            delU = cfg.kS + cfg.kV * rpm;
            delP = 0.5;
            return;
        }
        double winDt = Math.max(1e-4, dt);
        double tHi = Math.max(0.0, delaySec - 0.5 * winDt);
        double tLo = tHi + winDt;
        double age = 0.0;
        double uAcc = 0.0, pAcc = 0.0, wAcc = 0.0;
        int oldestIdx = (histHead - histCount + HIST_CAP) % HIST_CAP;
        for (int k = 1; k <= histCount; k++) {
            int idx = (histHead - k + HIST_CAP) % HIST_CAP;
            double a0 = age;
            double a1 = age + histDt[idx];
            double ov = Math.max(0.0, Math.min(a1, tLo) - Math.max(a0, tHi));
            if (ov > 0.0) {
                uAcc += obsU[idx] * ov;
                pAcc += histP[idx] * ov;
                wAcc += ov;
            }
            age = a1;
            if (age >= tLo) break;
        }
        if (wAcc > 1e-9) {
            delU = uAcc / wAcc;
            delP = pAcc / wAcc;
        } else {
            delU = obsU[oldestIdx];
            delP = histP[oldestIdx];
        }
    }

    /** Subtracts causal ball drag impulse from histU slot(s) at age [dead - 0.5*dt, dead - 0.5*dt + hmmDt]. */
    private void stampDelayedBall(double duBall, double dt, double hmmDt) {
        double tHi = Math.max(0.0, cfg.deadTimeSec - 0.5 * dt);
        double tLo = tHi + Math.max(1e-4, hmmDt);
        double age = 0.0;
        for (int k = 1; k <= histCount; k++) {
            int idx = (histHead - k + HIST_CAP) % HIST_CAP;
            double a0 = age;
            double a1 = age + histDt[idx];
            double ov = Math.max(0.0, Math.min(a1, tLo) - Math.max(a0, tHi));
            if (ov > 0.0) {
                double frac = ov / Math.max(1e-6, histDt[idx]);
                histU[idx] = Math.max(0.0, histU[idx] - duBall * frac);
            }
            age = a1;
            if (age >= tLo) break;
        }
    }

    private double predictRpm(double measRpm, double distU, double b0) {
        if (cfg.deadTimeSec <= 0.0 || b0 <= 0.0 || histCount == 0) return measRpm;
        double horizon = cfg.deadTimeSec + Math.max(0.0, cfg.rpmFilterTauSec);
        double span = 0.0;
        int used = 0;
        for (int k = 1; k <= histCount; k++) {
            span += histDt[(histHead - k + HIST_CAP) % HIST_CAP];
            used = k;
            if (span >= horizon) break;
        }
        double excess = Math.max(0.0, span - horizon);
        double coastTau = Math.max(0.15, cfg.coastTauSec);
        double w = measRpm;
        for (int k = used; k >= 1; k--) {
            int idx = (histHead - k + HIST_CAP) % HIST_CAP;
            double sdt = (k == used) ? Math.max(0.0, histDt[idx] - excess) : histDt[idx];
            if (sdt <= 0.0) continue;
            double dw = histP[idx] <= 1e-4
                    ? (-w / coastTau) : b0 * (histU[idx] - (cfg.kS + cfg.kV * w + distU));
            w = Math.max(0.0, w + dw * sdt);
        }
        return w;
    }

    private void addBallTransition(int sIdx, int kJump, double flow) {
        int dest = sIdx + kJump;
        if (dest <= 4) hmmPred[dest] += flow;
        else if (dest == 5) hmmPred[5] += flow;
        else if (dest == 6) hmmPred[6] += flow;
        else hmmPred[0] += flow;
    }

    private void stepHmmAndFault(double obsRaw, double uDel, double pDel, boolean feeding,
                                 boolean spinupReady, double measErr, double uEffCmd,
                                 double hmmDt, int nSamples) {
        double b0 = Math.max(200.0, cfg.plantAccel);
        double coastTau = Math.max(0.15, cfg.coastTauSec);
        double singleNoiseFloor = Math.max(3.0, cfg.noiseStdRpm);
        double singleFloorVar = singleNoiseFloor * singleNoiseFloor;
        int nUse = Math.max(1, nSamples);
        double rObsFloorVar = singleFloorVar / nUse;

        // Nominal 1-state KF innovation with strictly dt-scaled process noise
        double aNom = pDel <= 1e-4 ? (-kfW / coastTau) : b0 * (uDel - (cfg.kS + cfg.kV * kfW));
        double F = Math.max(0.5, 1.0 - (pDel <= 1e-4 ? hmmDt / coastTau : b0 * cfg.kV * hmmDt));
        double wp = Math.max(0.0, kfW + aNom * hmmDt);
        double qStd = Math.max(60.0, 0.04 * b0);
        double Pp = F * F * kfP + (qStd * hmmDt) * (qStd * hmmDt) + 0.08 * rObsFloorVar * (hmmDt / 0.024);
        double rObsUse = Math.max(rObsFloorVar, 1.18 * (rEstVar / nUse));
        double sObs = Pp + rObsUse;
        double yDrop = wp - obsRaw;

        // Exact continuous-time Poisson multi-stage Erlang transitions for B1..B4 and R1..R2
        boolean activeBall = cfg.ballDetectionEnabled && targetRpm > 300.0 && spinupReady;
        double tBall = Math.max(0.035, cfg.ballDurationSec);
        double muB = (4.0 / tBall) * hmmDt;
        double emB = Math.exp(-muB);
        double pb0 = emB;
        double pb1 = emB * muB;
        double pb2 = emB * muB * muB * 0.5;
        double pb3 = emB * muB * muB * muB / 6.0;
        double pbRem = Math.max(0.0, 1.0 - (pb0 + pb1 + pb2 + pb3));

        double muR = (2.0 / (0.75 * tBall)) * hmmDt;
        double emR = Math.exp(-muR);
        double pr0 = emR;
        double pr1 = emR * muR;
        double pr2p = Math.max(0.0, 1.0 - pr0 - pr1);

        double pFAdv = Math.min(0.95, 1.0 - Math.exp(-8.5 * hmmDt));
        double pBEnt = activeBall ? (1.0 - Math.exp(-(feeding ? 1.8 : 0.15) * hmmDt)) : 0.0;
        double pFEnt = (targetRpm > 300.0 && spinupReady) ? (1.0 - Math.exp(-0.50 * hmmDt)) : 0.0;
        double pFExit = 1.0 - Math.exp(-0.80 * hmmDt);

        for (int i = 0; i < 10; i++) hmmPred[i] = 0.0;
        // S0 (0)
        hmmPred[0] += hmm[0] * Math.max(1e-4, 1.0 - pBEnt - pFEnt);
        hmmPred[1] += hmm[0] * pBEnt;
        hmmPred[7] += hmm[0] * pFEnt;

        // B1..B4 (1..4) -> Poisson multi-stage advance; overflow exits to R1(5)/R2(6)/S0(0)
        for (int sIdx = 1; sIdx <= 4; sIdx++) {
            double mass = hmm[sIdx];
            if (mass <= 0.0) continue;
            addBallTransition(sIdx, 0, mass * pb0);
            addBallTransition(sIdx, 1, mass * pb1);
            addBallTransition(sIdx, 2, mass * pb2);
            addBallTransition(sIdx, 3, mass * pb3);
            if (sIdx == 1) hmmPred[5] += mass * pbRem;
            else if (sIdx == 2) hmmPred[6] += mass * pbRem;
            else hmmPred[0] += mass * pbRem;
        }

        // R1..R2 (5..6) -> S0 (or F3 if faulted)
        hmmPred[5] += hmm[5] * pr0;
        hmmPred[6] += hmm[5] * pr1;
        hmmPred[0] += hmm[5] * pr2p * (1.0 - 0.30 * pFaultRegime);
        hmmPred[9] += hmm[5] * pr2p * (0.30 * pFaultRegime);

        hmmPred[6] += hmm[6] * pr0;
        hmmPred[0] += hmm[6] * (1.0 - pr0) * (1.0 - 0.30 * pFaultRegime);
        hmmPred[9] += hmm[6] * (1.0 - pr0) * (0.30 * pFaultRegime);

        // F1..F3 (7..9) sustained fault progression
        hmmPred[7] += hmm[7] * (1.0 - pFAdv);
        hmmPred[8] += hmm[7] * (0.80 * pFAdv);
        hmmPred[0] += hmm[7] * (0.20 * pFAdv);
        hmmPred[8] += hmm[8] * (1.0 - pFAdv);
        hmmPred[9] += hmm[8] * (0.82 * pFAdv);
        hmmPred[0] += hmm[8] * (0.18 * pFAdv);
        hmmPred[9] += hmm[9] * Math.max(1e-4, 1.0 - pFExit - pBEnt);
        hmmPred[1] += hmm[9] * pBEnt;
        hmmPred[0] += hmm[9] * pFExit;

        // Physics-based inertia auto-drop (0.024 * b0) or optional BallTunar calibrated drop
        double b0Eff = isFaultRepairActive() ? Math.max(200.0, b0Hat) : b0;
        double expDrop;
        if (cfg.expectedBallDropRpm > 0.0) {
            double rpmScale = cfg.ballDropCalibRpm > 0.0
                    ? Range.clip(targetRpm / cfg.ballDropCalibRpm, 0.5, 2.0) : 1.0;
            expDrop = cfg.expectedBallDropRpm * rpmScale;
        } else {
            expDrop = Range.clip(0.024 * b0Eff, 45.0, 260.0);
        }
        double dBall = expDrop / tBall;
        double dBase = 0.75 * dFaultEst * pFaultRegime;
        hmmMean[0] = 0.0;
        hmmMean[1] = 0.78 * dBall + dBase; hmmMean[2] = 1.18 * dBall + dBase;
        hmmMean[3] = 1.05 * dBall + dBase; hmmMean[4] = 0.60 * dBall + dBase;
        hmmMean[5] = dBase; hmmMean[6] = dBase;
        hmmMean[7] = 0.75 * dFaultEst; hmmMean[8] = 0.75 * dFaultEst; hmmMean[9] = 0.75 * dFaultEst;
        double bVar = Math.pow(0.42 * dBall * hmmDt, 2);
        double fVar = Math.pow(Math.max(120.0, 0.06 * b0) * hmmDt, 2);
        hmmVar[0] = 0.0;
        hmmVar[1] = bVar; hmmVar[2] = bVar; hmmVar[3] = bVar; hmmVar[4] = bVar;
        hmmVar[5] = fVar; hmmVar[6] = fVar; hmmVar[7] = fVar; hmmVar[8] = fVar; hmmVar[9] = fVar;

        double maxLog = -1e18;
        for (int j = 0; j < 10; j++) {
            double vj = sObs + hmmVar[j];
            double er = yDrop - hmmMean[j] * hmmDt;
            double z2 = Math.min(16.0, (er * er) / vj);
            hmmLog[j] = -0.5 * Math.log(vj) - 0.5 * z2 + Math.log(Math.max(1e-15, hmmPred[j]));
            if (hmmLog[j] > maxLog) maxLog = hmmLog[j];
        }
        double tot = 0.0;
        for (int j = 0; j < 10; j++) { hmm[j] = Math.exp(hmmLog[j] - maxLog); tot += hmm[j]; }
        double invTot = 1.0 / Math.max(1e-15, tot);
        for (int j = 0; j < 10; j++) hmm[j] *= invTot;

        pBall = activeBall ? (hmm[1] + hmm[2] + hmm[3] + hmm[4]) : 0.0;
        double pRec = hmm[5] + hmm[6];
        double pFaultRaw = hmm[9] + 0.35 * hmm[8];

        // A real FTC ball never stays in contact > 3.5*tBall (~280-300 ms); sustained ball-sized
        // drag beyond that threshold is a severe fault (belt slip / dead motor), not a ball.
        boolean reclassifiedFault = false;
        if (pBall > 0.50) ballSustainedSec += hmmDt;
        else if (pBall < 0.25) ballSustainedSec = 0.0;
        if (activeBall && ballSustainedSec > Math.max(0.30, 3.5 * tBall)) {
            double bMass = hmm[1] + hmm[2] + hmm[3] + hmm[4];
            hmm[1] = 0.0; hmm[2] = 0.0; hmm[3] = 0.0; hmm[4] = 0.0;
            hmm[9] += bMass;
            pBall = 0.0;
            ballCooldown = 0.0;
            ballSustainedSec = 0.0;
            double dFaultNomTmp = Math.max(180.0, 0.09 * b0);
            double dObsTmp = Range.clip((yDrop / Math.max(hmmDt, 0.010)) / 0.75, dFaultNomTmp, 0.85 * b0);
            dFaultEst = Math.max(dFaultEst, dObsTmp);
            pFaultRegime = Math.max(pFaultRegime, 0.75);
            pFaultRaw = Math.max(pFaultRaw, hmm[9]);
            reclassifiedFault = true;
        }

        // Mode-matched KF update so both post-ball recovery and sustained faults track without drift
        double K = Pp / sObs;
        double wExp = wp - (pBall * dBall + 0.75 * dFaultEst * pFaultRegime) * hmmDt;
        kfW = reclassifiedFault ? obsRaw : Math.max(0.0, wExp + K * (obsRaw - wExp));
        kfP = Math.max(1.0, (1.0 - K) * Pp);

        if (pBall > 0.25) ballCooldown = Math.max(0.09, 1.2 * tBall);
        else ballCooldown = Math.max(0.0, ballCooldown - hmmDt);

        // Shot counter with hysteresis
        if (activeBall) {
            if (ballArmed && pBall > 0.85) { ballArmed = false; justShot = true; shotCount++; }
            else if (!ballArmed && pBall < 0.25) ballArmed = true;
        } else {
            ballArmed = true;
        }

        // Decoupled fault regime & 1.0 s confirmation timer (strictly gated off during balls/spin-up)
        boolean nonBall = (pBall < 0.10) && (ballCooldown <= 0.0) && (pRec < 0.35);
        lastNonBall = nonBall;
        double dFaultNom = Math.max(180.0, 0.09 * b0);
        if (targetRpm > 300.0 && spinupReady && nonBall) {
            pFaultRegime += (1.0 - Math.exp(-hmmDt / 0.12)) * (pFaultRaw - pFaultRegime);
            if (pFaultRaw > 0.25) {
                double dObs = Range.clip((yDrop / Math.max(hmmDt, 0.010)) / 0.75, 0.5 * dFaultNom, 0.85 * b0);
                dFaultEst += (1.0 - Math.exp(-hmmDt / 0.25)) * (dObs - dFaultEst);
            } else {
                dFaultEst += (1.0 - Math.exp(-hmmDt / 0.60)) * (dFaultNom - dFaultEst);
            }
            double deficitThresh = Math.max(40.0, Math.max(0.03 * targetRpm, 2.8 * singleNoiseFloor));
            boolean steadyDeficit = pFaultRegime > 0.65
                    || (measErr > deficitThresh && aFiltEst < 0.15 * b0
                        && uEffCmd > cfg.kS + cfg.kV * targetRpm + 0.05);
            if (steadyDeficit) faultTimerSec = Math.min(cfg.faultConfirmSec + 1.0, faultTimerSec + hmmDt);
            else if (pFaultRegime < 0.25 && Math.abs(measErr) < cfg.readyToleranceRpm) {
                faultTimerSec = Math.max(0.0, faultTimerSec - 2.0 * hmmDt);
            }
            if (faultTimerSec >= cfg.faultConfirmSec) faultConfirmed = true;
        } else if (targetRpm <= 300.0) {
            faultTimerSec = 0.0;
            pFaultRegime *= Math.exp(-hmmDt / 0.30);
        }
        pFault = Math.max(hmm[9], pFaultRegime);

        // Online calm noise tracker (maintained in single-sample variance units)
        if (nonBall && pFault < 0.25 && Math.abs(yDrop) < 6.0 * singleNoiseFloor) {
            double obsVarExcess = yDrop * yDrop - Math.max(0.0, sObs - rObsUse);
            double estSingleR = Range.clip(obsVarExcess * nUse, singleFloorVar, 16.0 * singleFloorVar);
            rEstVar += (1.0 - Math.exp(-hmmDt / 0.50)) * (estSingleR - rEstVar);
        }

        lastYDrop = yDrop;
        lastHmmDt = hmmDt;
    }

    private void updateFaultRepairEstimator(double uDel, double pDel, boolean nonBall,
                                            double measErr, double dt, double b0Nom, double noiseFloor) {
        boolean repairOn = isFaultRepairActive();
        double kvScale = Range.clip(cfg.kV / KV_REF, 0.25, 2.5);
        if (repairOn && nonBall) {
            // Asymmetric uBias scaled by kV: trims DOWN fast on overshoot
            if (measErr < 0.0) {
                uBias = Math.max(0.0, uBias + (0.0120 * kvScale) * Math.max(-80.0, measErr) * dt);
            } else if (aFiltEst < 0.05 * b0Nom) {
                double kUp = (measErr > 20.0 ? 0.0105 : 0.0060) * kvScale;
                uBias = Math.min(0.32, uBias + kUp * Math.min(120.0, measErr) * dt);
            }

            // dt-invariant time-accumulated (>= 30 ms) 1D RLS on effective gain b0Hat
            if (!rlsWinInit || dt <= 1e-4) {
                rlsStartRaw = rawRpm; rlsStartFilt = rpm;
                rlsAccDt = 0.0; rlsAccU = 0.0; rlsMinP = 1.0;
                rlsAllNonBall = true; rlsWinInit = true;
            } else {
                rlsAccDt += dt;
                rlsAccU += uDel * dt;
                rlsMinP = Math.min(rlsMinP, pDel);
                if (rlsAccDt >= 0.030) {
                    if (rlsAllNonBall && rlsMinP > 1e-4 && rlsAccDt <= 0.15) {
                        double wMid = 0.5 * (rpm + rlsStartFilt);
                        double uMean = rlsAccU / rlsAccDt;
                        double du = uMean - (cfg.kS + cfg.kV * wMid + uBias);
                        double aObs = (rawRpm - rlsStartRaw) / rlsAccDt;
                        if (du > 0.070 && aObs > 40.0 && aObs < 1.2 * b0Nom) {
                            double rMeas = (2.0 * noiseFloor * noiseFloor) / (rlsAccDt * rlsAccDt)
                                    + Math.pow(0.05 * b0Nom, 2);
                            double forget = Math.max(0.50, Math.pow(0.94, rlsAccDt / 0.025));
                            double pPred = pB0 / forget;
                            double kRls = (pPred * du) / (du * du * pPred + rMeas);
                            b0Hat = Range.clip(b0Hat + kRls * (aObs - b0Hat * du), 0.45 * b0Nom, 1.03 * b0Nom);
                            pB0 = Range.clip((1.0 - kRls * du) * pPred, 100.0 * 100.0, Math.pow(0.55 * b0Nom, 2));
                        }
                    }
                    rlsStartRaw = rawRpm; rlsStartFilt = rpm;
                    rlsAccDt = 0.0; rlsAccU = 0.0; rlsMinP = 1.0; rlsAllNonBall = true;
                }
            }
            uBiasSmooth += (1.0 - Math.exp(-dt / 0.045)) * (uBias - uBiasSmooth);
        } else {
            rlsWinInit = false;
            if (!repairOn) {
                uBias *= Math.exp(-dt / 0.50);
                uBiasSmooth *= Math.exp(-dt / 0.25);
                b0Hat += (1.0 - Math.exp(-dt / 0.50)) * (b0Nom - b0Hat);
            }
        }
    }

    private void writePowers(double p1, double p2, boolean force) {
        if (motor1 != null && (force || Double.isNaN(lastWritten1) || Math.abs(p1 - lastWritten1) > 1e-3)) {
            motor1.setPower(p1);
            lastWritten1 = p1;
        }
        if (motor2 != null && (force || Double.isNaN(lastWritten2) || Math.abs(p2 - lastWritten2) > 1e-3)) {
            motor2.setPower(p2);
            lastWritten2 = p2;
        }
    }

    // ---- Telemetry & state getters
    public double rpm() { return rpm; }
    public double rawRpm() { return rawRpm; }
    public double predictedRpm() { return predictedRpm; }
    public double targetRpm() { return mode == Mode.VELOCITY ? targetRpm : 0.0; }
    public double errorRpm() { return targetRpm() - rpm; }
    public double power() { return power; }
    public double batteryVoltage() { return batteryV; }
    public double voltage() { return batteryV; }

    public int ticks() {
        if (Double.isNaN(encPrevSec) && encoderMotor != null) {
            ticks = encoderMotor.getCurrentPosition();
        }
        return ticks;
    }

    public boolean hasSecondMotor() { return motor2 != null; }

    public boolean isReady() {
        boolean inBand = mode == Mode.VELOCITY && targetRpm > 0.0
                && Math.abs(targetRpm - rpm) <= cfg.readyToleranceRpm;
        return cfg.readySettleSec <= 0.0 ? inBand : (inBand && readyInBandSec >= cfg.readySettleSec);
    }

    public double ballProbability() { return pBall; }
    public double getBallProb() { return pBall; }
    public double faultProbability() { return pFault; }
    public double getFaultProb() { return pFault; }
    public boolean isFaultConfirmed() { return faultConfirmed; }
    public boolean isFaultRepairActive() { return faultConfirmed && (cfg.faultAutoRepairEnabled || manualFaultRepair); }
    public double estimatedBiasU() { return uBiasSmooth; }
    public double estimatedAccel() { return b0Hat; }
    public int shotCount() { return shotCount; }
    public int getShotCount() { return shotCount; }
    public boolean justShot() { return justShot; }
    public void resetShotCount() { shotCount = 0; }

    public String statusSummary() {
        return String.format(Locale.US,
                "RPM %.0f/%.0f pwr %.2f V %.1f %s | pB %.2f pF %.2f%s shots %d",
                rpm, targetRpm(), power, batteryV, isReady() ? "RDY" : "...",
                pBall, pFault,
                isFaultConfirmed() ? (isFaultRepairActive() ? " [FAULT+REPAIR]" : " [FAULT!]") : "",
                shotCount);
    }
}
