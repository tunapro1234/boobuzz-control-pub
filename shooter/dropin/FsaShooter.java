package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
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
 *   - Finite-Spectrum-Assignment (FSA) time-indexed dead-time predictor (dt-invariant: 20-120 Hz)
 *   - Fast 50 ms raw battery voltage compensation on Feedforward ONLY (never divides PI)
 *   - Generalized dt-invariant HMM_Duration ball-impact detector + WriteStamp FSA attenuation
 *   - 1.0 s decoupled mechanism-fault detector (belt slip / dead motor / high-R battery)
 *     with optional online (uBias + b0Hat) KeepFSA repair (OFF by default; enable via Config or button)
 *
 * 3-line OpMode usage:
 *   FsaShooter shooter = new FsaShooter(m1, m2, 28.0, voltageSensor).loadJson();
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
    private static final int HIST_CAP = 128; // >1.0 s even at 120 Hz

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
        /** Expected RPM drop per ball; <= 0 auto-scales to 0.08 * targetRpm (works without BallTunar). */
        public double expectedBallDropRpm = 0.0;
        public double ballDurationSec = 0.080;
        public double writeStampAlpha = 0.65;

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
                c.ballDurationSec = j.optDouble("ballDurationSec", c.ballDurationSec);
                c.writeStampAlpha = j.optDouble("writeStampAlpha", c.writeStampAlpha);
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
                j.put("ballDurationSec", ballDurationSec);
                j.put("writeStampAlpha", writeStampAlpha);
                j.put("ballDetectionEnabled", ballDetectionEnabled);
                j.put("faultAutoRepairEnabled", faultAutoRepairEnabled);
                j.put("faultConfirmSec", faultConfirmSec);
            } catch (Exception ignored) { }
            return j;
        }

        public boolean saveJson(String path) {
            File f = new File(path != null ? path : DEFAULT_JSON_PATH);
            File parent = f.getParentFile();
            if (parent != null && !parent.exists()) parent.mkdirs();
            try (OutputStreamWriter w = new OutputStreamWriter(
                    new FileOutputStream(f), StandardCharsets.UTF_8)) {
                w.write(toJson().toString(2));
                w.write('\n');
                return true;
            } catch (Exception e) {
                return false;
            }
        }
    }

    // ---- Hardware
    private final DcMotorEx motor1;
    private final DcMotorEx motor2; // null for 1-motor shooters
    private final double ticksPerRev;
    private final VoltageSensor voltageSensor;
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
    private double integ, integTarget = Double.NaN, readyInBandSec;
    private double sinceTargetChangeSec = 10.0, lastTargetForTransition = 0.0;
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
    private double kfW, kfP = 225.0, rEstVar = 210.25, dFaultEst = 400.0;
    private double pBall, pFault, pFaultRegime, ballCooldown, faultTimerSec;
    private boolean ballArmed = true, justShot, faultConfirmed, manualFaultRepair;
    private int shotCount;

    // Online decoupled (uBias, b0Hat) KeepFSA fault repair + 2-frame accel history
    private double uBias, uBiasSmooth, b0Hat = 3500.0, pB0 = 1600.0 * 1600.0;
    private double r1Raw, r2Raw, f1Filt, f2Filt, u1Del, dt1, delU, delP;
    private boolean nb1, nb2;
    private int hist2Count;

    /** 1-motor constructor (automatically enforces RUN_WITHOUT_ENCODER + FLOAT). */
    public FsaShooter(DcMotorEx motor1, double ticksPerRev, VoltageSensor voltageSensor) {
        this(motor1, null, ticksPerRev, voltageSensor);
    }

    /** 2-motor constructor (automatically enforces RUN_WITHOUT_ENCODER + FLOAT). */
    public FsaShooter(DcMotorEx motor1, DcMotorEx motor2, double ticksPerRev, VoltageSensor voltageSensor) {
        this.motor1 = motor1;
        this.motor2 = motor2;
        this.ticksPerRev = Math.max(1.0, ticksPerRev);
        this.voltageSensor = voltageSensor;
        configureMotor(motor1);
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

    public FsaShooter setConfig(Config config) {
        this.cfg = (config != null) ? config : new Config();
        this.b0Hat = Math.max(200.0, this.cfg.plantAccel);
        this.rEstVar = Math.pow(Math.max(3.0, this.cfg.noiseStdRpm), 2);
        return this;
    }

    public FsaShooter setGains(double kS, double kV, double kP, double kI, double kQ,
                               double deadTimeSec, double plantAccel) {
        cfg.kS = kS; cfg.kV = kV; cfg.kP = kP; cfg.kI = kI; cfg.kQ = kQ;
        cfg.deadTimeSec = deadTimeSec; cfg.plantAccel = plantAccel;
        this.b0Hat = Math.max(200.0, plantAccel);
        return this;
    }

    /** Optional ball-impact profile (from BallTunarOpMode); skip to use auto 0.08 * targetRpm rule. */
    public FsaShooter setBallProfile(double dropRpm, double durationSec) {
        cfg.expectedBallDropRpm = Math.max(0.0, dropRpm);
        cfg.ballDurationSec = Range.clip(durationSec, 0.035, 0.250);
        return this;
    }

    public FsaShooter setDirections(boolean motor1Reverse, boolean motor2Reverse) {
        motor1.setDirection(motor1Reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        if (motor2 != null) {
            motor2.setDirection(motor2Reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        lastWritten1 = Double.NaN; lastWritten2 = Double.NaN;
        return this;
    }

    public FsaShooter setGearRatio(double wheelPerEncoder) {
        this.wheelPerEncoder = wheelPerEncoder > 0 ? wheelPerEncoder : 1.0;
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
        integ = 0.0; integTarget = Double.NaN; readyInBandSec = 0.0;
        histHead = 0; histCount = 0;
        detInit = false; pBall = 0.0; pFault = 0.0; pFaultRegime = 0.0;
        ballCooldown = 0.0; faultTimerSec = 0.0; ballArmed = true; justShot = false;
        faultConfirmed = false; uBias = 0.0; uBiasSmooth = 0.0;
        b0Hat = Math.max(200.0, cfg.plantAccel);
        pB0 = Math.pow(0.45 * b0Hat, 2);
        rEstVar = Math.pow(Math.max(3.0, cfg.noiseStdRpm), 2);
        hist2Count = 0; reachedTargetOnce = false; sinceTargetChangeSec = 10.0;
        for (int i = 0; i < 10; i++) hmm[i] = 0.0;
        hmm[0] = 0.99; hmm[7] = 0.01;
    }

    // ---- Main update loop (call once per OpMode loop)
    public void update() { update(true); }

    /** Optional overload: pass feeding=true while feeder/indexer is pushing balls. */
    public void update(boolean feeding) {
        long now = System.nanoTime();
        double dt = lastNs == 0L ? 0.0 : Math.min(0.10, Math.max(0.0, (now - lastNs) * 1e-9));
        lastNs = now;

        // 1. 50 ms raw battery voltage poll (FF only, zero LPF lag)
        if (voltageSensor != null && (lastVoltNs == 0L || now - lastVoltNs >= VOLTAGE_POLL_NS)) {
            double vRead = voltageSensor.getVoltage();
            if (vRead > 1.0 && !Double.isNaN(vRead)) batteryV = vRead;
            lastVoltNs = now;
        }
        double vComp = Range.clip(batteryV, MIN_VOLTAGE, MAX_VOLTAGE);

        // 2. Encoder velocity (with 16-bit REV Hub wrap expansion) + time-constant LPF
        ticks = motor1.getCurrentPosition();
        double velTicks = expandVelocity(ticks, motor1.getVelocity(), now * 1e-9);
        rawRpm = (encoderReversed ? -1.0 : 1.0) * velTicks * 60.0 / ticksPerRev * wheelPerEncoder;
        if (cfg.rpmFilterTauSec > 0.0 && dt > 0.0 && dt < 0.10) {
            rpm += (dt / (cfg.rpmFilterTauSec + dt)) * (rawRpm - rpm);
        } else {
            rpm = rawRpm;
        }

        justShot = false;
        double out;
        if (mode == Mode.VELOCITY) {
            if (Math.abs(targetRpm - lastTargetForTransition) > 60.0) {
                sinceTargetChangeSec = 0.0;
                reachedTargetOnce = false;
                lastTargetForTransition = targetRpm;
            } else {
                sinceTargetChangeSec += dt;
            }
            double measErr = targetRpm - rpm;
            if (Math.abs(measErr) <= Math.max(60.0, 0.08 * targetRpm)) reachedTargetOnce = true;

            if (Double.isNaN(integTarget) || Math.abs(targetRpm - integTarget) > 120.0) integ = 0.0;
            integTarget = targetRpm;

            // 3. Decoupled HMM_Duration ball detector + 1.0 s fault detector
            lookupDelayedObs(cfg.deadTimeSec);
            boolean spinupReady = reachedTargetOnce || sinceTargetChangeSec >= 1.5;
            updateDetectorAndFault(delU, delP, feeding, spinupReady, measErr, dt);

            // 4. Optional KeepFSA repair (only when confirmed AND enabled by config or driver button)
            boolean repairOn = isFaultRepairActive();
            double uBiasUse = repairOn ? uBiasSmooth : 0.0;
            double b0Use = repairOn ? b0Hat : Math.max(200.0, cfg.plantAccel);

            double iTerm = cfg.kI * integ;
            double distU = (iTerm * vComp / NOMINAL_VOLTAGE) + uBiasUse;
            predictedRpm = predictRpm(rpm, distU, b0Use);

            // 5. Feedforward (voltage-compensated) + FSA Quad-PI (never voltage-divided)
            double err = targetRpm - predictedRpm;
            double ff = (cfg.kS + cfg.kV * targetRpm + uBiasUse) * (NOMINAL_VOLTAGE / vComp);
            double gBoost = (repairOn && err > 0.0)
                    ? Math.min(1.65, Math.max(1.0, cfg.plantAccel / Math.max(200.0, b0Use))) : 1.0;
            double quad = cfg.kQ > 0.0 ? (cfg.kQ * gBoost) * err * Math.abs(err) : 0.0;
            out = Range.clip(ff + (cfg.kP * gBoost) * err + quad + iTerm, 0.0, 1.0);

            if (cfg.kI != 0.0 && Math.abs(measErr) < cfg.iZoneRpm
                    && !(out >= 1.0 && measErr > 0.0) && !(out <= 0.0 && measErr < 0.0)) {
                double lim = 0.10 / Math.abs(cfg.kI);
                integ = Range.clip(integ + measErr * dt, -lim, lim);
            }

            // 6. WriteStamp FSA buffer push (attenuates excess u during ball contact ONLY)
            double uEff = out * vComp / NOMINAL_VOLTAGE;
            double uEq = cfg.kS + cfg.kV * rpm + distU;
            double uStored = (cfg.ballDetectionEnabled && uEff > uEq)
                    ? uEq + (uEff - uEq) * Math.max(0.0, 1.0 - cfg.writeStampAlpha * pBall) : uEff;
            pushHistory(uStored, uEff, out, dt);

            boolean inBand = Math.abs(measErr) <= cfg.readyToleranceRpm;
            readyInBandSec = inBand ? Math.min(10.0, readyInBandSec + dt) : 0.0;
        } else if (mode == Mode.OPEN_LOOP) {
            predictedRpm = rpm; integ = 0.0; readyInBandSec = 0.0; histCount = 0; pBall = 0.0;
            out = openLoopPower;
        } else {
            predictedRpm = rpm; integ = 0.0; readyInBandSec = 0.0; histCount = 0; pBall = 0.0;
            out = 0.0;
        }

        power = out;
        double p1 = (mode == Mode.OPEN_LOOP && motorMask == MotorMask.MOTOR2) ? 0.0 : out;
        double p2 = (mode == Mode.OPEN_LOOP && motorMask == MotorMask.MOTOR1) ? 0.0 : out;
        writePowers(p1, p2, false);
    }

    private double expandVelocity(int pos, double hubVel, double nowSec) {
        double el = nowSec - encPrevSec;
        if (Double.isNaN(el) || el < 0.0) {
            encPrevPos = pos; encPrevSec = nowSec; encPosVel = hubVel;
        } else if (el >= 0.010) {
            if (el <= 0.25) encPosVel = (pos - encPrevPos) / el;
            encPrevPos = pos; encPrevSec = nowSec;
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

    private void lookupDelayedObs(double delaySec) {
        if (histCount == 0) {
            delU = cfg.kS + cfg.kV * rpm;
            delP = 0.5;
            return;
        }
        double span = 0.0;
        int idx = (histHead - 1 + HIST_CAP) % HIST_CAP;
        for (int k = 1; k <= histCount; k++) {
            idx = (histHead - k + HIST_CAP) % HIST_CAP;
            span += histDt[idx];
            if (span >= delaySec) break;
        }
        delU = obsU[idx];
        delP = histP[idx];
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

    private void updateDetectorAndFault(double uDel, double pDel, boolean feeding,
                                        boolean spinupReady, double measErr, double dt) {
        if (!detInit || dt <= 1e-4) {
            kfW = rawRpm; kfP = Math.pow(Math.max(4.0, cfg.noiseStdRpm), 2);
            detInit = true; pBall = 0.0;
            return;
        }
        double b0 = Math.max(200.0, cfg.plantAccel);
        double coastTau = Math.max(0.15, cfg.coastTauSec);
        double noiseFloor = Math.max(3.0, cfg.noiseStdRpm);
        double rFloorVar = noiseFloor * noiseFloor;

        // Nominal 1-state KF innovation (positive yDrop = wheel slowed more than nominal model)
        double aNom = pDel <= 1e-4 ? (-kfW / coastTau) : b0 * (uDel - (cfg.kS + cfg.kV * kfW));
        double F = Math.max(0.5, 1.0 - (pDel <= 1e-4 ? dt / coastTau : b0 * cfg.kV * dt));
        double wp = Math.max(0.0, kfW + aNom * dt);
        double qStd = Math.max(60.0, 0.04 * b0);
        double Pp = F * F * kfP + (qStd * dt) * (qStd * dt) + 0.08 * rFloorVar;
        double rUse = Math.max(rFloorVar, 1.18 * rEstVar);
        double sObs = Pp + rUse;
        double yDrop = wp - rawRpm;

        // Generalized dt-invariant transition rates (Erlang explicit-duration ball & recovery chains)
        boolean activeBall = cfg.ballDetectionEnabled && targetRpm > 300.0 && spinupReady;
        double tBall = Math.max(0.035, cfg.ballDurationSec);
        double pBAdv = Math.min(0.98, 1.0 - Math.exp(-(4.0 / tBall) * dt));
        double pRAdv = Math.min(0.98, 1.0 - Math.exp(-(2.0 / (0.75 * tBall)) * dt));
        double pFAdv = Math.min(0.95, 1.0 - Math.exp(-8.5 * dt));
        double pBEnt = activeBall ? (1.0 - Math.exp(-(feeding ? 1.8 : 0.15) * dt)) : 0.0;
        double pFEnt = (targetRpm > 300.0 && spinupReady) ? (1.0 - Math.exp(-0.50 * dt)) : 0.0;
        double pFExit = 1.0 - Math.exp(-0.80 * dt);

        for (int i = 0; i < 10; i++) hmmPred[i] = 0.0;
        // S0 (0)
        hmmPred[0] += hmm[0] * Math.max(1e-4, 1.0 - pBEnt - pFEnt);
        hmmPred[1] += hmm[0] * pBEnt;
        hmmPred[7] += hmm[0] * pFEnt;
        // B1..B4 (1..4) -> R1 (5); never jumps to Fault!
        hmmPred[1] += hmm[1] * (1.0 - pBAdv); hmmPred[2] += hmm[1] * (0.88 * pBAdv); hmmPred[5] += hmm[1] * (0.12 * pBAdv);
        hmmPred[2] += hmm[2] * (1.0 - pBAdv); hmmPred[3] += hmm[2] * (0.82 * pBAdv); hmmPred[5] += hmm[2] * (0.18 * pBAdv);
        hmmPred[3] += hmm[3] * (1.0 - pBAdv); hmmPred[4] += hmm[3] * (0.65 * pBAdv); hmmPred[5] += hmm[3] * (0.35 * pBAdv);
        hmmPred[4] += hmm[4] * (1.0 - pBAdv); hmmPred[5] += hmm[4] * pBAdv;
        // R1..R2 (5..6) -> S0 (or F3 if faulted)
        hmmPred[5] += hmm[5] * (1.0 - pRAdv); hmmPred[6] += hmm[5] * pRAdv;
        hmmPred[6] += hmm[6] * (1.0 - pRAdv);
        hmmPred[0] += hmm[6] * pRAdv * (1.0 - 0.30 * pFaultRegime);
        hmmPred[9] += hmm[6] * pRAdv * (0.30 * pFaultRegime);
        // F1..F3 (7..9) sustained fault progression
        hmmPred[7] += hmm[7] * (1.0 - pFAdv); hmmPred[8] += hmm[7] * (0.80 * pFAdv); hmmPred[0] += hmm[7] * (0.20 * pFAdv);
        hmmPred[8] += hmm[8] * (1.0 - pFAdv); hmmPred[9] += hmm[8] * (0.82 * pFAdv); hmmPred[0] += hmm[8] * (0.18 * pFAdv);
        hmmPred[9] += hmm[9] * Math.max(1e-4, 1.0 - pFExit - pBEnt);
        hmmPred[1] += hmm[9] * pBEnt;
        hmmPred[0] += hmm[9] * pFExit;

        // Generalized emission means scaled to THIS robot's ball drop & duration
        double expDrop = cfg.expectedBallDropRpm > 0.0
                ? cfg.expectedBallDropRpm : Math.max(40.0, 0.08 * targetRpm);
        double dBall = expDrop / tBall;
        double dBase = dFaultEst * pFaultRegime;
        hmmMean[0] = 0.0;
        hmmMean[1] = 0.78 * dBall + dBase; hmmMean[2] = 1.18 * dBall + dBase;
        hmmMean[3] = 1.05 * dBall + dBase; hmmMean[4] = 0.60 * dBall + dBase;
        hmmMean[5] = dBase; hmmMean[6] = dBase;
        hmmMean[7] = 0.75 * dFaultEst; hmmMean[8] = 0.75 * dFaultEst; hmmMean[9] = 0.75 * dFaultEst;
        double bVar = Math.pow(0.32 * dBall * dt, 2);
        double fVar = Math.pow(Math.max(120.0, 0.06 * b0) * dt, 2);
        hmmVar[0] = 0.0;
        hmmVar[1] = bVar; hmmVar[2] = bVar; hmmVar[3] = bVar; hmmVar[4] = bVar;
        hmmVar[5] = fVar; hmmVar[6] = fVar; hmmVar[7] = fVar; hmmVar[8] = fVar; hmmVar[9] = fVar;

        double maxLog = -1e18;
        for (int j = 0; j < 10; j++) {
            double vj = sObs + hmmVar[j];
            double er = yDrop - hmmMean[j] * dt;
            double z2 = Math.min(16.0, (er * er) / vj);
            hmmLog[j] = -0.5 * Math.log(vj) - 0.5 * z2 + Math.log(Math.max(1e-15, hmmPred[j]));
            if (hmmLog[j] > maxLog) maxLog = hmmLog[j];
        }
        double tot = 0.0;
        for (int j = 0; j < 10; j++) { hmm[j] = Math.exp(hmmLog[j] - maxLog); tot += hmm[j]; }
        for (int j = 0; j < 10; j++) hmm[j] /= Math.max(1e-15, tot);

        pBall = activeBall ? (hmm[1] + hmm[2] + hmm[3] + hmm[4]) : 0.0;
        double pRec = hmm[5] + hmm[6];
        double pFaultRaw = hmm[9] + 0.35 * hmm[8];

        // Mode-matched KF update so post-ball recovery tracks cleanly
        double K = Pp / sObs;
        double wExp = wp - (pBall * dBall) * dt;
        kfW = Math.max(0.0, wExp + K * (rawRpm - wExp));
        kfP = Math.max(1.0, (1.0 - K) * Pp);

        if (pBall > 0.25) ballCooldown = Math.max(0.09, 1.2 * tBall);
        else ballCooldown = Math.max(0.0, ballCooldown - dt);

        // Shot counter with hysteresis
        if (activeBall) {
            if (ballArmed && pBall > 0.85) { ballArmed = false; justShot = true; shotCount++; }
            else if (!ballArmed && pBall < 0.25) ballArmed = true;
        } else {
            ballArmed = true;
        }

        // Decoupled fault regime & 1.0 s confirmation timer (strictly gated off during balls/spin-up)
        boolean nonBall = (pBall < 0.10) && (ballCooldown <= 0.0) && (pRec < 0.35);
        double dFaultNom = Math.max(180.0, 0.09 * b0);
        if (targetRpm > 300.0 && spinupReady && nonBall) {
            pFaultRegime += (1.0 - Math.exp(-dt / 0.12)) * (pFaultRaw - pFaultRegime);
            if (pFaultRaw > 0.25) {
                double dObs = Range.clip((yDrop / Math.max(dt, 0.010)) / 0.75, 0.5 * dFaultNom, 0.40 * b0);
                dFaultEst += (1.0 - Math.exp(-dt / 0.25)) * (dObs - dFaultEst);
            } else {
                dFaultEst += (1.0 - Math.exp(-dt / 0.60)) * (dFaultNom - dFaultEst);
            }
            boolean steadyDeficit = pFaultRegime > 0.65
                    || (measErr > Math.max(40.0, 2.8 * noiseFloor) && power > cfg.kS + cfg.kV * targetRpm + 0.05);
            if (steadyDeficit) faultTimerSec = Math.min(cfg.faultConfirmSec + 1.0, faultTimerSec + dt);
            else if (pFaultRegime < 0.25 && Math.abs(measErr) < cfg.readyToleranceRpm)
                faultTimerSec = Math.max(0.0, faultTimerSec - 2.0 * dt);
            if (faultTimerSec >= cfg.faultConfirmSec) faultConfirmed = true;
        } else if (targetRpm <= 300.0) {
            faultTimerSec = 0.0; pFaultRegime *= Math.exp(-dt / 0.30);
        }
        pFault = Math.max(hmm[9], pFaultRegime);

        // Online calm noise tracker
        if (nonBall && pFault < 0.25 && Math.abs(yDrop) < 6.0 * noiseFloor) {
            double estR = Range.clip(yDrop * yDrop - Math.max(0.0, sObs - rUse), rFloorVar, 16.0 * rFloorVar);
            rEstVar += (1.0 - Math.exp(-dt / 0.50)) * (estR - rEstVar);
        }

        // Online (uBias + b0Hat) KeepFSA adaptation with asymmetric downward decay
        updateFaultRepairEstimator(uDel, pDel, nonBall, measErr, dt, b0, noiseFloor);
    }

    private void updateFaultRepairEstimator(double uDel, double pDel, boolean nonBall,
                                            double measErr, double dt, double b0Nom, double noiseFloor) {
        boolean repairOn = isFaultRepairActive();
        double dtTwo = dt + dt1;
        if (repairOn && nonBall) {
            double aFilt = (hist2Count >= 2 && dtTwo >= 0.020)
                    ? (rpm - f2Filt) / dtTwo : 0.0;
            // Asymmetric uBias: trims DOWN fast on overshoot (prevents re-grabbing belt spike!)
            if (measErr < 0.0) {
                uBias = Math.max(0.0, uBias + 0.0120 * Math.max(-80.0, measErr) * dt);
            } else if (aFilt < 0.05 * b0Nom) {
                double kUp = measErr > 20.0 ? 0.0105 : 0.0060;
                uBias = Math.min(0.32, uBias + kUp * Math.min(120.0, measErr) * dt);
            }
            // 1D RLS on effective gain b0Hat during clean non-ball acceleration frames
            if (hist2Count >= 2 && nb1 && nb2 && pDel > 1e-4 && dtTwo >= 0.025 && dtTwo <= 0.12) {
                double wMid = 0.5 * (rpm + f2Filt);
                double du = 0.5 * (uDel + u1Del) - (cfg.kS + cfg.kV * wMid + uBias);
                double aObs = (rawRpm - r2Raw) / dtTwo;
                if (du > 0.070 && aObs > 40.0 && aObs < 1.2 * b0Nom) {
                    double rMeas = (2.0 * noiseFloor * noiseFloor) / (dtTwo * dtTwo) + Math.pow(0.05 * b0Nom, 2);
                    double pPred = pB0 / 0.94;
                    double kRls = (pPred * du) / (du * du * pPred + rMeas);
                    b0Hat = Range.clip(b0Hat + kRls * (aObs - b0Hat * du), 0.45 * b0Nom, 1.03 * b0Nom);
                    pB0 = Range.clip((1.0 - kRls * du) * pPred, 100.0 * 100.0, Math.pow(0.55 * b0Nom, 2));
                }
            }
            uBiasSmooth += (1.0 - Math.exp(-dt / 0.045)) * (uBias - uBiasSmooth);
        } else if (!repairOn) {
            uBias *= Math.exp(-dt / 0.50);
            uBiasSmooth *= Math.exp(-dt / 0.25);
            b0Hat += (1.0 - Math.exp(-dt / 0.50)) * (b0Nom - b0Hat);
        }

        // Shift 2-frame history
        r2Raw = r1Raw; r1Raw = rawRpm;
        f2Filt = f1Filt; f1Filt = rpm;
        u1Del = uDel; dt1 = dt;
        nb2 = nb1; nb1 = nonBall;
        if (hist2Count < 2) hist2Count++;
    }

    private void writePowers(double p1, double p2, boolean force) {
        if (force || Double.isNaN(lastWritten1) || Math.abs(p1 - lastWritten1) > 1e-3) {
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
    public int ticks() { return ticks; }
    public boolean hasSecondMotor() { return motor2 != null; }

    public boolean isReady() {
        boolean inBand = mode == Mode.VELOCITY && targetRpm > 0.0
                && Math.abs(targetRpm - rpm) <= cfg.readyToleranceRpm;
        return cfg.readySettleSec <= 0.0 ? inBand : (inBand && readyInBandSec >= cfg.readySettleSec);
    }

    public double ballProbability() { return pBall; }
    public double faultProbability() { return pFault; }
    public boolean isFaultConfirmed() { return faultConfirmed; }
    public boolean isFaultRepairActive() { return faultConfirmed && (cfg.faultAutoRepairEnabled || manualFaultRepair); }
    public double estimatedBiasU() { return uBiasSmooth; }
    public double estimatedAccel() { return b0Hat; }
    public int shotCount() { return shotCount; }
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
