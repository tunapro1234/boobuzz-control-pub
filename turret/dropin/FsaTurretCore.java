package org.firstinspires.ftc.teamcode;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

/**
 * Pure Java 8 next-generation turret controller:
 * <ol>
 *   <li><b>Sensor + FSA State Predictor</b> ({@value #HIST_CAP}-slot zero-alloc ring buffer):
 *       rolls forward both {@code omegaPred} and {@code thetaPred} over queued 12V-equivalent
 *       commands using {@code uEff = c.u - dHat} and exact first-order exponential integration
 *       driven by {@link TurretFfModel#steadySpeedForPower(double, double)}, and extrapolates
 *       the moving target by {@code thetaRefPred = thetaRef + omegaFf * L}.</li>
 *   <li><b>Outer Loop</b> ({@code omegaFf + C1 Linear-Sqrt}): zero trapezoid launch lag,
 *       immediate full-throttle launch on large steps, C1-smooth braking near target, and
 *       honest {@code omegaMinMoveDegS} deadband-jump handling (no sub-breakout creep
 *       hallucination or limit-cycle chatter).</li>
 *   <li><b>Inner Loop</b> (Parametric FF + {@code kPVel} + Derivative-Free 2-State ESO/DOB +
 *       {@code 12/V} battery compensation for DC motors only; regulated CR servos use {@code vScale = 1.0}):
 *       zero-windup saturation-safe disturbance observer feeding {@code dHat} into both output and FSA rollout.</li>
 *   <li><b>Safety &amp; Soft Limits</b>: hard clamp to {@code [minAngleDeg, maxAngleDeg]},
 *       cable-rip guard past {@code maxAngleDeg + emergencyMarginDeg} / {@code minAngleDeg - emergencyMarginDeg}
 *       blocking outward power while permitting inward return-to-safe-zone recovery, and
 *       {@link #isStalled()} alarm when {@code |dHat| >= 0.95 * dMax} and {@code |measOmegaDegS| < 8 deg/s}
 *       for {@code > 0.5 s}.</li>
 * </ol>
 *
 * <p>Zero external dependencies and zero heap allocations in {@link #update}.
 */
public final class FsaTurretCore {

    public static final String DEFAULT_JSON_PATH = "/sdcard/FIRST/tunar/turret_tunar.json";
    public static final int HIST_CAP = 128;

    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double MIN_VOLTAGE = 8.0;
    private static final double MAX_VOLTAGE = 14.5;
    private static final double MAX_VALID_DT = 0.25;

    public enum ActuatorType {
        DC_MOTOR,
        CR_SERVO
    }

    /** Complete controller, plant, safety, and parametric FF configuration with zero-dependency JSON I/O. */
    public static final class Config {
        public ActuatorType actuatorType = ActuatorType.DC_MOTOR;
        public TurretFfModel ffModel = new TurretFfModel();

        // Plant dynamics
        public double tauSec = 0.045;
        public double deadTimeSec = 0.040;

        // Outer loop (C1 Linear-Sqrt)
        public double kPPos = 10.0;
        public double aBrakeDegS2 = 1600.0;

        // Inner velocity loop + Derivative-Free 2-State ESO/DOB
        public double kPVel = 0.0018;
        public double tauDobSec = 0.075;
        public double dMax = 0.25;

        // Safety & soft limits
        public double minAngleDeg = -180.0;
        public double maxAngleDeg = 180.0;
        public double emergencyMarginDeg = 5.0;
        public double stopBandDeg = 1.5;
        public double onTargetTolDeg = 1.5;
        public double stallConfirmSec = 0.50;
        public double faultConfirmSec = 1.0;
        public double faultClearSec = 2.0;
        public double faultDobFrac = 0.80;
        public double maxPower = 1.0;

        // Runtime feature switches (useful for A/B diagnostics)
        public boolean dobEnabled = true;
        public boolean fsaEnabled = true;

        public String loadStatus = "defaults";

        public Config copy() {
            Config c = new Config();
            c.actuatorType = this.actuatorType;
            c.ffModel = this.ffModel != null ? this.ffModel.copy() : new TurretFfModel();
            c.tauSec = this.tauSec;
            c.deadTimeSec = this.deadTimeSec;
            c.kPPos = this.kPPos;
            c.aBrakeDegS2 = this.aBrakeDegS2;
            c.kPVel = this.kPVel;
            c.tauDobSec = this.tauDobSec;
            c.dMax = this.dMax;
            c.minAngleDeg = this.minAngleDeg;
            c.maxAngleDeg = this.maxAngleDeg;
            c.emergencyMarginDeg = this.emergencyMarginDeg;
            c.stopBandDeg = this.stopBandDeg;
            c.onTargetTolDeg = this.onTargetTolDeg;
            c.stallConfirmSec = this.stallConfirmSec;
            c.faultConfirmSec = this.faultConfirmSec;
            c.faultClearSec = this.faultClearSec;
            c.faultDobFrac = this.faultDobFrac;
            c.maxPower = this.maxPower;
            c.dobEnabled = this.dobEnabled;
            c.fsaEnabled = this.fsaEnabled;
            c.loadStatus = this.loadStatus;
            return c;
        }

        /** Zero-dependency JSON serializer. */
        public String toJson() {
            TurretFfModel m = ffModel != null ? ffModel : new TurretFfModel();
            StringBuilder sb = new StringBuilder(1024);
            sb.append("{\n");
            sb.append("  \"actuatorType\": \"").append(actuatorType.name()).append("\",\n");
            sb.append("  \"tauSec\": ").append(fmt(tauSec)).append(",\n");
            sb.append("  \"deadTimeSec\": ").append(fmt(deadTimeSec)).append(",\n");
            sb.append("  \"kPPos\": ").append(fmt(kPPos)).append(",\n");
            sb.append("  \"aBrakeDegS2\": ").append(fmt(aBrakeDegS2)).append(",\n");
            sb.append("  \"kPVel\": ").append(fmt(kPVel)).append(",\n");
            sb.append("  \"tauDobSec\": ").append(fmt(tauDobSec)).append(",\n");
            sb.append("  \"dMax\": ").append(fmt(dMax)).append(",\n");
            sb.append("  \"kSGyroPerKrpm\": ").append(fmt(m.kSGyroPerKrpm)).append(",\n");
            sb.append("  \"kVGyroPerKrpm\": ").append(fmt(m.kVGyroPerKrpm)).append(",\n");
            sb.append("  \"minAngleDeg\": ").append(fmt(minAngleDeg)).append(",\n");
            sb.append("  \"maxAngleDeg\": ").append(fmt(maxAngleDeg)).append(",\n");
            sb.append("  \"emergencyMarginDeg\": ").append(fmt(emergencyMarginDeg)).append(",\n");
            sb.append("  \"stopBandDeg\": ").append(fmt(stopBandDeg)).append(",\n");
            sb.append("  \"onTargetTolDeg\": ").append(fmt(onTargetTolDeg)).append(",\n");
            sb.append("  \"stallConfirmSec\": ").append(fmt(stallConfirmSec)).append(",\n");
            sb.append("  \"maxPower\": ").append(fmt(maxPower)).append(",\n");
            sb.append("  \"dobEnabled\": ").append(dobEnabled).append(",\n");
            sb.append("  \"fsaEnabled\": ").append(fsaEnabled).append(",\n");
            sb.append("  \"pos\": ");
            appendDirJson(sb, m.pos);
            sb.append(",\n");
            sb.append("  \"neg\": ");
            appendDirJson(sb, m.neg);
            sb.append("\n}\n");
            return sb.toString();
        }

        private static void appendDirJson(StringBuilder sb, TurretFfModel.DirModel d) {
            sb.append("{\n");
            sb.append("    \"modelType\": \"").append(d.modelType.name()).append("\",\n");
            sb.append("    \"kS\": ").append(fmt(d.kS)).append(",\n");
            sb.append("    \"kV\": ").append(fmt(d.kV)).append(",\n");
            sb.append("    \"a\": ").append(fmt(d.a)).append(",\n");
            sb.append("    \"omegaAsym\": ").append(fmt(d.omegaAsym)).append(",\n");
            sb.append("    \"uBreakout\": ").append(fmt(d.uBreakout)).append(",\n");
            sb.append("    \"omegaMinMoveDegS\": ").append(fmt(d.omegaMinMoveDegS)).append(",\n");
            sb.append("    \"omegaMaxDegS\": ").append(fmt(d.omegaMaxDegS)).append(",\n");
            sb.append("    \"rmseU\": ").append(fmt(d.rmseU)).append(",\n");
            sb.append("    \"r2\": ").append(fmt(d.r2)).append("\n");
            sb.append("  }");
        }

        private static String fmt(double v) {
            if (!Double.isFinite(v)) return "0.0";
            return Double.toString(v);
        }

        /** Zero-dependency JSON deserializer supporting nested pos/neg DirModel blocks. */
        public static Config fromJson(String json) {
            Config c = new Config();
            if (json == null || json.trim().isEmpty()) {
                c.loadStatus = "empty json -> defaults";
                return c;
            }
            try {
                String posBlock = extractObjectBlock(json, "pos");
                String negBlock = extractObjectBlock(json, "neg");
                String topOnly = stripObjectBlock(stripObjectBlock(json, "pos"), "neg");

                String actStr = readString(topOnly, "actuatorType", c.actuatorType.name());
                c.actuatorType = parseActuatorType(actStr, c.actuatorType);
                c.tauSec = readDouble(topOnly, "tauSec", c.tauSec);
                c.deadTimeSec = readDouble(topOnly, "deadTimeSec", c.deadTimeSec);
                c.kPPos = readDouble(topOnly, "kPPos", c.kPPos);
                c.aBrakeDegS2 = readDouble(topOnly, "aBrakeDegS2", c.aBrakeDegS2);
                c.kPVel = readDouble(topOnly, "kPVel", c.kPVel);
                c.tauDobSec = readDouble(topOnly, "tauDobSec", c.tauDobSec);
                c.dMax = readDouble(topOnly, "dMax", c.dMax);
                c.ffModel.kSGyroPerKrpm = readDouble(topOnly, "kSGyroPerKrpm", c.ffModel.kSGyroPerKrpm);
                c.ffModel.kVGyroPerKrpm = readDouble(topOnly, "kVGyroPerKrpm", c.ffModel.kVGyroPerKrpm);
                c.minAngleDeg = readDouble(topOnly, "minAngleDeg", c.minAngleDeg);
                c.maxAngleDeg = readDouble(topOnly, "maxAngleDeg", c.maxAngleDeg);
                c.emergencyMarginDeg = readDouble(topOnly, "emergencyMarginDeg", c.emergencyMarginDeg);
                c.stopBandDeg = readDouble(topOnly, "stopBandDeg", c.stopBandDeg);
                c.onTargetTolDeg = readDouble(topOnly, "onTargetTolDeg", c.onTargetTolDeg);
                c.stallConfirmSec = readDouble(topOnly, "stallConfirmSec", c.stallConfirmSec);
                c.maxPower = readDouble(topOnly, "maxPower", c.maxPower);
                c.dobEnabled = readBoolean(topOnly, "dobEnabled", c.dobEnabled);
                c.fsaEnabled = readBoolean(topOnly, "fsaEnabled", c.fsaEnabled);

                if (posBlock != null) parseDirBlock(posBlock, c.ffModel.pos);
                if (negBlock != null) parseDirBlock(negBlock, c.ffModel.neg);
                c.loadStatus = "loaded";
            } catch (Exception e) {
                c.loadStatus = "parse error (" + e.getMessage() + ") -> partial/defaults";
            }
            return c;
        }

        private static void parseDirBlock(String block, TurretFfModel.DirModel d) {
            String mt = readString(block, "modelType", d.modelType.name());
            d.modelType = parseModelType(mt, d.modelType);
            d.kS = readDouble(block, "kS", d.kS);
            d.kV = readDouble(block, "kV", d.kV);
            d.a = readDouble(block, "a", d.a);
            d.omegaAsym = readDouble(block, "omegaAsym", d.omegaAsym);
            d.uBreakout = readDouble(block, "uBreakout", d.uBreakout);
            d.omegaMinMoveDegS = readDouble(block, "omegaMinMoveDegS", d.omegaMinMoveDegS);
            d.omegaMaxDegS = readDouble(block, "omegaMaxDegS", d.omegaMaxDegS);
            d.rmseU = readDouble(block, "rmseU", d.rmseU);
            d.r2 = readDouble(block, "r2", d.r2);
        }

        /** Atomic write via sibling .tmp + renameTo (with direct-write fallback). */
        public boolean saveToFile(String path) {
            File target = new File(path != null ? path : DEFAULT_JSON_PATH);
            File parent = target.getParentFile();
            if (parent != null && !parent.exists() && !parent.mkdirs() && !parent.exists()) {
                return false;
            }
            String payload = toJson();
            File tmp = new File(target.getPath() + ".tmp");
            try (OutputStreamWriter w = new OutputStreamWriter(
                    new FileOutputStream(tmp), StandardCharsets.UTF_8)) {
                w.write(payload);
                w.flush();
            } catch (Exception e) {
                return false;
            }
            if (target.exists() && !tmp.renameTo(target)) {
                // Fallback for filesystems where renameTo cannot overwrite existing target
                if (target.delete() && tmp.renameTo(target)) {
                    return true;
                }
                try (OutputStreamWriter w = new OutputStreamWriter(
                        new FileOutputStream(target), StandardCharsets.UTF_8)) {
                    w.write(payload);
                    w.flush();
                    //noinspection ResultOfMethodCallIgnored
                    tmp.delete();
                    return true;
                } catch (Exception e) {
                    return false;
                }
            }
            if (!target.exists() && !tmp.renameTo(target)) {
                return false;
            }
            return true;
        }

        public static Config loadFromFile(String path) {
            File f = new File(path != null ? path : DEFAULT_JSON_PATH);
            if (!f.exists()) {
                Config c = new Config();
                c.loadStatus = "missing (" + f.getPath() + ")";
                return c;
            }
            try (BufferedReader br = new BufferedReader(
                    new InputStreamReader(new FileInputStream(f), StandardCharsets.UTF_8))) {
                StringBuilder sb = new StringBuilder();
                String line;
                while ((line = br.readLine()) != null) {
                    sb.append(line).append('\n');
                }
                Config c = fromJson(sb.toString());
                if ("loaded".equals(c.loadStatus)) {
                    c.loadStatus = "loaded " + f.getName();
                }
                return c;
            } catch (Exception e) {
                Config c = new Config();
                c.loadStatus = "read error (" + e.getMessage() + ")";
                return c;
            }
        }
    }

    // =========================================================================
    // Auto-Synthesis of Gains from Identified Plant Parameters
    // =========================================================================

    /**
     * Synthesizes a balanced {@link Config} from identified {@link TurretFfModel},
     * {@code tauSec}, {@code deadTimeSec}, and {@code brakeSoftnessFrac} (typically
     * 0.45, 0.60, or 0.75 of physical deceleration capacity).
     */
    public static Config synthesizeConfig(ActuatorType actuatorType,
                                          TurretFfModel model,
                                          double tauSec,
                                          double deadTimeSec,
                                          double brakeSoftnessFrac) {
        Config cfg = new Config();
        cfg.actuatorType = actuatorType != null ? actuatorType : ActuatorType.DC_MOTOR;
        cfg.ffModel = model != null ? model.copy() : new TurretFfModel();
        cfg.tauSec = clamp(tauSec, 0.015, 0.250);
        cfg.deadTimeSec = clamp(deadTimeSec, 0.005, 0.140);

        double omegaMax = cfg.ffModel.maxSpeedSymmetric();
        double minMove = cfg.ffModel.maxMinMoveSpeed();
        boolean isDeadbandJump = minMove > TurretFfModel.DEADBAND_JUMP_THRESH_DEG_S;

        // Reference local slope at mid-speed
        double midSpeed = Math.max(40.0, 0.50 * omegaMax);
        double kvNom = 0.5 * (cfg.ffModel.localKv(midSpeed, 0.0) + cfg.ffModel.localKv(-midSpeed, 0.0));
        double b0 = 1.0 / Math.max(1e-6, kvNom * cfg.tauSec);

        // Inner velocity P gain (FSA removes deadTimeSec from the velocity loop, so inner BW is tau-limited)
        double lamVel = Math.max(0.032, Math.max(0.75 * cfg.deadTimeSec, 0.85 * cfg.tauSec));
        double kpVel = 1.0 / Math.max(10.0, b0 * lamVel);
        if (isDeadbandJump) {
            // Keep inner P gentle when actuator cannot modulate smoothly below minMove
            kpVel *= 0.45;
        }
        cfg.kPVel = clamp(kpVel, 0.00015, 0.015);

        // Physical braking deceleration capacity & softness fraction
        double effStopTime = (cfg.actuatorType == ActuatorType.DC_MOTOR)
                ? Math.max(0.030, 1.75 * cfg.tauSec + cfg.deadTimeSec)
                : Math.max(0.030, 2.0 * cfg.tauSec + cfg.deadTimeSec);
        double aPhys = clamp(omegaMax / effStopTime, 350.0, 4800.0);
        if (isDeadbandJump) {
            aPhys = Math.min(aPhys, 1600.0);
        }
        double soft = clamp(brakeSoftnessFrac, 0.30, 0.90);
        cfg.aBrakeDegS2 = clamp(soft * aPhys, 200.0, 3800.0);

        // Outer position linear gain (inner loop + FSA gives fast effective tracking lag)
        double outerLag = Math.max(0.050, 1.25 * cfg.tauSec + 0.65 * cfg.deadTimeSec);
        double kpPos = 1.0 / outerLag;
        if (isDeadbandJump) {
            kpPos = Math.min(kpPos, 7.5);
        }
        cfg.kPPos = clamp(kpPos, 3.5, 14.0);

        // Derivative-free 2-state ESO/DOB time constant (~0.075 s; delay-aligned uDelayed allows crisp tracking)
        cfg.tauDobSec = clamp(Math.max(0.065, 0.85 * (cfg.tauSec + cfg.deadTimeSec)), 0.065, 0.090);
        cfg.dMax = 0.25;

        // Deadband hold stopBand for deadband-jump actuators
        if (isDeadbandJump) {
            // Must exceed half the minimum coasted step so single breakout pulse lands inside hold band
            double minStep = minMove * (0.5 * cfg.deadTimeSec + 0.5 * cfg.tauSec);
            cfg.stopBandDeg = clamp(Math.max(1.5, 0.75 * minStep), 1.5, 3.2);
            cfg.onTargetTolDeg = Math.max(2.0, cfg.stopBandDeg * 1.1);
        } else {
            cfg.stopBandDeg = 0.25;
            cfg.onTargetTolDeg = 1.5;
        }

        return cfg;
    }

    // =========================================================================
    // Runtime Controller State (Zero Heap Allocation on Hot Path)
    // =========================================================================

    private Config cfg;

    // FSA ring buffer (stores actual clipped 12V-equivalent power u12V and dt)
    private final double[] histU = new double[HIST_CAP];
    private final double[] histDt = new double[HIST_CAP];
    private int histHead = 0;
    private int histCount = 0;

    // 2-State ESO/DOB state
    private boolean initialized = false;
    private double omegaModel = 0.0;
    private double dHat = 0.0;

    // Deadband-jump hold hysteresis latch
    private boolean inDeadbandHold = false;
    private double deadbandCooldownSec = 0.0;

    // Safety, stall & 1.0 s DOB fault alert state
    private double stallTimerSec = 0.0;
    private boolean stalled = false;
    private double faultAlertTimerSec = 0.0;
    private boolean faultAlertActive = false;
    private double faultClearTimerSec = 0.0;
    private boolean emergencyLimitTripped = false;

    // Total Recovery simple single-loop position PIDF state
    private boolean simplePidfMode = false;
    private double recPosInteg = 0.0;
    private double lastMeasAngleDeg = 0.0;

    // Diagnostics (readable without allocation)
    private double lastThetaPred = 0.0;
    private double lastOmegaPred = 0.0;
    private double lastThetaRefPred = 0.0;
    private double lastOmegaCmd = 0.0;
    private double lastUff = 0.0;
    private double lastUfb = 0.0;
    private double lastU12V = 0.0;
    private double lastUMotor = 0.0;
    private double lastClampedTarget = 0.0;

    public FsaTurretCore(Config config) {
        this.cfg = (config != null) ? config.copy() : new Config();
    }

    public Config config() {
        return cfg;
    }

    public void setConfig(Config config) {
        this.cfg = (config != null) ? config.copy() : new Config();
    }

    /**
     * Enables or disables Total Recovery simple single-loop position PIDF mode
     * (bypasses Cascade, FSA predictor, Linear-Sqrt, and DOB).
     */
    public void setSimplePidfMode(boolean enabled) {
        if (this.simplePidfMode == enabled) return;
        this.simplePidfMode = enabled;
        recPosInteg = 0.0;
        reset(lastMeasAngleDeg);
    }

    /** True when running in Total Recovery simple single-loop position PIDF mode. */
    public boolean isSimplePidfMode() {
        return simplePidfMode;
    }

    public void reset() {
        histHead = 0;
        histCount = 0;
        initialized = false;
        omegaModel = 0.0;
        dHat = 0.0;
        inDeadbandHold = false;
        deadbandCooldownSec = 0.0;
        stallTimerSec = 0.0;
        stalled = false;
        faultAlertTimerSec = 0.0;
        faultAlertActive = false;
        faultClearTimerSec = 0.0;
        emergencyLimitTripped = false;
        recPosInteg = 0.0;
        lastThetaPred = 0.0;
        lastOmegaPred = 0.0;
        lastThetaRefPred = 0.0;
        lastOmegaCmd = 0.0;
        lastUff = 0.0;
        lastUfb = 0.0;
        lastU12V = 0.0;
        lastUMotor = 0.0;
    }

    /** Resets all controller states cleanly at the given measured turret angle (deg). */
    public void reset(double initAngleDeg) {
        reset();
        double cleanAngle = safeFinite(initAngleDeg, 0.0);
        lastMeasAngleDeg = cleanAngle;
        lastThetaPred = cleanAngle;
        lastThetaRefPred = cleanAngle;
    }

    /**
     * Runs one control tick of FSA + Linear-Sqrt + Parametric FF + 2-State ESO/DOB + actuator-gated 12/V.
     *
     * @param dtSec          loop period in seconds
     * @param measAngleDeg   measured turret angle in degrees (0 = front, + = left)
     * @param measOmegaDegS  measured turret angular velocity in deg/s
     * @param targetAngleDeg desired turret angle in degrees (hard-clamped to soft limits)
     * @param omegaFfDegS    kinematic angular velocity feedforward ({@code omega_sotm - omega_gyro})
     * @param batteryVoltage measured battery voltage (V)
     * @param shooterRpm     current shooter flywheel speed (RPM, 0 if off)
     * @return motor/servo power command in {@code [-maxPower, +maxPower]}
     */
    public double update(double dtSec,
                         double measAngleDeg,
                         double measOmegaDegS,
                         double targetAngleDeg,
                         double omegaFfDegS,
                         double batteryVoltage,
                         double shooterRpm) {
        // 0. Sanitize all inputs against NaN / Infinity
        if (!Double.isFinite(dtSec) || dtSec <= 0.0 || dtSec > MAX_VALID_DT
                || !Double.isFinite(measAngleDeg) || !Double.isFinite(measOmegaDegS)
                || !Double.isFinite(targetAngleDeg)) {
            lastUMotor = 0.0;
            lastU12V = 0.0;
            return 0.0;
        }
        double omegaFf = safeFinite(omegaFfDegS, 0.0);
        double vBat = (Double.isFinite(batteryVoltage) && batteryVoltage > 1.0)
                ? clamp(batteryVoltage, MIN_VOLTAGE, MAX_VOLTAGE)
                : NOMINAL_VOLTAGE;
        double rpm = (Double.isFinite(shooterRpm) && shooterRpm > 0.0) ? shooterRpm : 0.0;
        lastMeasAngleDeg = measAngleDeg;
        double tau = Math.max(0.010, cfg.tauSec);
        double deadL = Math.max(0.0, cfg.deadTimeSec);

        // 0b. Cable-rip emergency flag if turret exceeds [minAngle - margin, maxAngle + margin]:
        //     never push further outward, while still permitting inward return-to-safe-zone recovery.
        double emMargin = Math.max(1.0, cfg.emergencyMarginDeg);
        boolean pastUpperEm = measAngleDeg > cfg.maxAngleDeg + emMargin;
        boolean pastLowerEm = measAngleDeg < cfg.minAngleDeg - emMargin;
        emergencyLimitTripped = pastUpperEm || pastLowerEm;

        // Hard clamp target to [minAngleDeg, maxAngleDeg]
        double clampedTarget = clamp(targetAngleDeg, cfg.minAngleDeg, cfg.maxAngleDeg);
        lastClampedTarget = clampedTarget;

        if (simplePidfMode) {
            return updateSimplePidf(dtSec, measAngleDeg, measOmegaDegS, clampedTarget,
                    vBat, rpm, pastUpperEm, pastLowerEm);
        }
        if (((clampedTarget >= cfg.maxAngleDeg - 1e-6 || measAngleDeg >= cfg.maxAngleDeg) && omegaFf > 0.0)
                || ((clampedTarget <= cfg.minAngleDeg + 1e-6 || measAngleDeg <= cfg.minAngleDeg) && omegaFf < 0.0)) {
            omegaFf = 0.0;
        }

        if (!initialized) {
            omegaModel = measOmegaDegS;
            dHat = 0.0;
            initialized = true;
        }

        // 1. Derivative-Free 2-State ESO/DOB update (driven by delayed clipped u12V -> zero windup;
        //    +0.5*dtSec aligns model with the midpoint of finite-difference velocity measurement)
        double uDelayed = lookupDelayedU(deadL + 0.5 * dtSec);
        if (cfg.dobEnabled && cfg.dMax > 1e-6) {
            updateEsoDob(dtSec, uDelayed, measOmegaDegS, tau, rpm);
        } else {
            dHat = 0.0;
            omegaModel = measOmegaDegS;
        }
        double dEst = cfg.dobEnabled ? dHat : 0.0;

        // 2. FSA State Predictor rollout over queued commands in [t - L, t]
        double thetaPred = measAngleDeg;
        double omegaPred = measOmegaDegS;
        double lRolled = 0.0;
        if (cfg.fsaEnabled && deadL > 1e-6 && histCount > 0) {
            // Find how many recent slots cover deadL seconds
            double acc = 0.0;
            int steps = 0;
            while (steps < histCount && acc < deadL) {
                int idx = ringIndexFromNewest(steps);
                acc += histDt[idx];
                steps++;
            }
            // Roll forward chronologically from oldest in window to newest
            double excess = Math.max(0.0, acc - deadL);
            for (int k = steps - 1; k >= 0; k--) {
                int idx = ringIndexFromNewest(k);
                double stepDt = histDt[idx];
                if (k == steps - 1 && excess > 0.0) {
                    stepDt = Math.max(0.0, stepDt - excess);
                }
                if (stepDt <= 1e-9) continue;
                double uEff = histU[idx] - dEst;
                double omegaEq = cfg.ffModel.steadySpeedForPower(uEff, rpm);
                double decay = Math.exp(-stepDt / tau);
                double omegaNext = omegaEq + (omegaPred - omegaEq) * decay;
                thetaPred += 0.5 * (omegaPred + omegaNext) * stepDt;
                omegaPred = omegaNext;
                lRolled += stepDt;
            }
        }
        double thetaRefPred = clamp(clampedTarget + omegaFf * lRolled, cfg.minAngleDeg, cfg.maxAngleDeg);
        lastThetaPred = thetaPred;
        lastOmegaPred = omegaPred;
        lastThetaRefPred = thetaRefPred;

        // 3. Outer Loop: omegaFf + C1-smooth Linear-Sqrt
        double eTheta = thetaRefPred - thetaPred;
        double kP = Math.max(0.1, cfg.kPPos);
        double aBrake = Math.max(10.0, cfg.aBrakeDegS2);
        double eb = aBrake / (2.0 * kP * kP);
        double absE = Math.abs(eTheta);
        double omegaApproach;
        if (absE <= 2.0 * eb) {
            omegaApproach = kP * eTheta;
        } else {
            omegaApproach = Math.copySign(Math.sqrt(2.0 * aBrake * (absE - eb)), eTheta);
        }

        double maxPos = cfg.ffModel.maxSpeed(1.0);
        double maxNeg = cfg.ffModel.maxSpeed(-1.0);
        double omegaCmdRaw = clamp(omegaFf + omegaApproach, -maxNeg, maxPos);

        // Honest omegaMinMoveDegS handling for deadband-jump actuators (e.g. SWYFT CR)
        double maxMinMove = cfg.ffModel.maxMinMoveSpeed();
        double omegaCmd = omegaCmdRaw;
        boolean holdZeroPower = false;
        if (maxMinMove > TurretFfModel.DEADBAND_JUMP_THRESH_DEG_S) {
            double dirMinMove = cfg.ffModel.minMoveSpeed(omegaCmdRaw >= 0.0 ? 1.0 : -1.0);
            double stopBand = Math.max(0.25, cfg.stopBandDeg);
            boolean slowRef = Math.abs(omegaFf) < dirMinMove * 0.85;
            double measErr = Math.abs(clampedTarget - measAngleDeg);

            if (deadbandCooldownSec > 0.0) {
                deadbandCooldownSec = Math.max(0.0, deadbandCooldownSec - dtSec);
            }

            if (inDeadbandHold) {
                if (measErr > stopBand * 1.35 || !slowRef) {
                    inDeadbandHold = false;
                }
            } else if (slowRef && absE <= stopBand && measErr <= stopBand * 1.45) {
                inDeadbandHold = true;
                deadbandCooldownSec = deadL + 1.2 * tau;
            }

            if (inDeadbandHold) {
                holdZeroPower = true;
                omegaCmd = 0.0;
            } else if (Math.abs(omegaCmdRaw) > 1e-6 && Math.abs(omegaCmdRaw) < dirMinMove) {
                if (deadbandCooldownSec > 0.0 || (absE <= stopBand && measErr <= stopBand * 1.45)) {
                    holdZeroPower = true;
                    omegaCmd = 0.0;
                } else {
                    // Command minimum sustainable speed; FSA cuts to 0 as soon as thetaPred enters stopBand
                    omegaCmd = Math.copySign(dirMinMove, omegaCmdRaw);
                }
            }
        } else {
            inDeadbandHold = false;
        }
        lastOmegaCmd = omegaCmd;

        // 4. Inner Loop: Parametric FF + kPVel + dHat + DC-motor-only 12/V compensation
        double uFF;
        double uFB;
        double u12V;
        double uMotor;
        double maxPwr = clamp(cfg.maxPower, 0.0, 1.0);
        double vScale = (cfg.actuatorType == ActuatorType.DC_MOTOR) ? (NOMINAL_VOLTAGE / vBat) : 1.0;

        if (holdZeroPower) {
            uFF = 0.0;
            uFB = 0.0;
            if (cfg.actuatorType == ActuatorType.CR_SERVO) {
                // Regulated CR servos must output strictly 0.0 in hold (zero sub-breakout buzzing)
                u12V = 0.0;
            } else {
                // Sub-breakout static drag hold for DC motors: cancels external drag without moving/chattering
                double holdCap = 0.85 * Math.min(cfg.ffModel.breakoutPower(1.0, rpm),
                        cfg.ffModel.breakoutPower(-1.0, rpm));
                u12V = (Math.abs(dEst) > 0.015) ? clamp(dEst, -holdCap, holdCap) : 0.0;
            }
        } else {
            uFF = cfg.ffModel.powerForSpeed(omegaCmd, rpm);
            uFB = cfg.kPVel * (omegaCmd - omegaPred);
            u12V = uFF + uFB + dEst;
        }

        // Never push further outside soft limits (also blocks outward command past emergency margin while permitting inward recovery)
        boolean softLimitBlockingOutward = false;
        if ((measAngleDeg >= cfg.maxAngleDeg || pastUpperEm) && u12V > 0.0) {
            u12V = 0.0;
            softLimitBlockingOutward = true;
        } else if ((measAngleDeg <= cfg.minAngleDeg || pastLowerEm) && u12V < 0.0) {
            u12V = 0.0;
            softLimitBlockingOutward = true;
        }

        uMotor = clamp(u12V * vScale, -maxPwr, maxPwr);
        if (!Double.isFinite(uMotor)) {
            uMotor = 0.0;
        }

        lastUff = uFF;
        lastUfb = uFB;
        lastU12V = u12V;
        lastUMotor = uMotor;

        // Record actual clipped actuator command into FSA history ring buffer (12V-normalized for DC motor, direct for CR servo)
        double uActual12V = uMotor / vScale;
        pushHistory(uActual12V, dtSec);

        // 5. Stall alarm: |dHat| >= 0.95 * dMax AND low measured speed (< 8 deg/s) sustained for >= stallConfirmSec
        if (cfg.dobEnabled && cfg.dMax > 1e-6
                && Math.abs(dHat) >= 0.95 * cfg.dMax
                && Math.abs(measOmegaDegS) < 8.0) {
            stallTimerSec += dtSec;
            if (stallTimerSec >= cfg.stallConfirmSec) {
                stalled = true;
            }
        } else {
            stallTimerSec = Math.max(0.0, stallTimerSec - 2.0 * dtSec);
            if (stallTimerSec <= 0.0) {
                stalled = false;
            }
        }

        // 6. DOB fault alert (sustained tracking error with high disturbance; auto-clears after healthy hold)
        if (cfg.dobEnabled && cfg.dMax > 1e-6) {
            double absErr = Math.abs(clampedTarget - measAngleDeg);
            double absDHat = Math.abs(dHat);
            double dobFaultFrac = clamp(cfg.faultDobFrac, 0.20, 1.0);
            double dobClearFrac = Math.min(0.60, 0.75 * dobFaultFrac);
            double faultConfirmSec = Math.max(0.10, cfg.faultConfirmSec);
            double faultClearSec = Math.max(0.10, cfg.faultClearSec);
            if (!softLimitBlockingOutward && !inDeadbandHold
                    && absErr > Math.max(cfg.onTargetTolDeg, 4.0)
                    && absDHat >= dobFaultFrac * cfg.dMax) {
                faultAlertTimerSec += dtSec;
                faultClearTimerSec = 0.0;
                if (faultAlertTimerSec >= faultConfirmSec) {
                    faultAlertActive = true;
                }
            } else if (!softLimitBlockingOutward
                    && absErr <= Math.max(cfg.onTargetTolDeg, 3.0)
                    && absDHat < dobClearFrac * cfg.dMax) {
                faultAlertTimerSec = 0.0;
                if (faultAlertActive) {
                    faultClearTimerSec += dtSec;
                    if (faultClearTimerSec >= faultClearSec) {
                        faultAlertActive = false;
                        faultClearTimerSec = 0.0;
                    }
                }
            } else {
                faultAlertTimerSec = Math.max(0.0, faultAlertTimerSec - 2.0 * dtSec);
                faultClearTimerSec = 0.0;
            }
        } else {
            faultAlertTimerSec = 0.0;
            faultAlertActive = false;
            faultClearTimerSec = 0.0;
        }

        return uMotor;
    }

    /**
     * Total Recovery simple single-loop position PIDF mode: bypasses Cascade, FSA predictor,
     * Linear-Sqrt, and DOB completely. Enforces soft limits, cable-rip guard, maxPower cap,
     * and DC_MOTOR-only 12/vBat scaling (CR_SERVO stays 1.0).
     */
    private double updateSimplePidf(double dtSec,
                                    double measAngleDeg,
                                    double measOmegaDegS,
                                    double clampedTarget,
                                    double vBat,
                                    double rpm,
                                    boolean pastUpperEm,
                                    boolean pastLowerEm) {
        double errDeg = clampedTarget - measAngleDeg;
        double stopBand = Math.max(0.25, cfg.stopBandDeg);
        double maxPwr = clamp(cfg.maxPower, 0.0, 1.0);
        double vScale = (cfg.actuatorType == ActuatorType.DC_MOTOR) ? (NOMINAL_VOLTAGE / vBat) : 1.0;

        double uFF;
        double uFB;
        double u12V;
        double uMotor;

        if (Math.abs(errDeg) <= stopBand) {
            // Inside stopBand: strictly 0.0 output (zero CR-servo buzz), decay recovery integrator gently
            inDeadbandHold = true;
            recPosInteg *= Math.exp(-dtSec / 0.25);
            uFF = 0.0;
            uFB = 0.0;
            u12V = 0.0;
            uMotor = 0.0;
        } else {
            inDeadbandHold = false;
            double sign = Math.signum(errDeg);
            double kPPosRec = 0.008;
            double kIPosRec = 0.004;
            double kDPosRec = 0.0012;

            uFF = sign * cfg.ffModel.breakoutPower(sign, rpm);
            double pTerm = clamp(kPPosRec * errDeg, -maxPwr, maxPwr);
            double iTerm = clamp(kIPosRec * recPosInteg, -0.25, 0.25);
            double dTerm = clamp(-kDPosRec * measOmegaDegS, -0.50, 0.50);
            uFB = pTerm + iTerm + dTerm;
            u12V = uFF + uFB;

            // Enforce soft limits and cable-rip guard (never push further outward)
            if ((measAngleDeg >= cfg.maxAngleDeg || pastUpperEm) && u12V > 0.0) {
                u12V = 0.0;
            } else if ((measAngleDeg <= cfg.minAngleDeg || pastLowerEm) && u12V < 0.0) {
                u12V = 0.0;
            }

            uMotor = clamp(u12V * vScale, -maxPwr, maxPwr);
            if (!Double.isFinite(uMotor)) {
                uMotor = 0.0;
            }

            // Anti-windup integral active within |errDeg| < 35 deg, capped at +/-0.25 power
            if (Math.abs(errDeg) < 35.0) {
                boolean satHi = uMotor >= maxPwr && errDeg > 0.0;
                boolean satLo = uMotor <= -maxPwr && errDeg < 0.0;
                if (!satHi && !satLo) {
                    double iLim = 0.25 / kIPosRec;
                    recPosInteg = clamp(recPosInteg + errDeg * dtSec, -iLim, iLim);
                }
            } else {
                recPosInteg *= Math.exp(-dtSec / 0.25);
            }
        }

        dHat = 0.0;
        omegaModel = measOmegaDegS;
        stallTimerSec = 0.0;
        stalled = false;
        faultAlertTimerSec = 0.0;
        faultAlertActive = false;
        faultClearTimerSec = 0.0;

        lastThetaPred = measAngleDeg;
        lastOmegaPred = measOmegaDegS;
        lastThetaRefPred = clampedTarget;
        lastOmegaCmd = 0.0;
        lastUff = uFF;
        lastUfb = uFB;
        lastU12V = u12V;
        lastUMotor = uMotor;

        return uMotor;
    }

    /**
     * Derivative-free 2-state Extended State Observer / Disturbance Observer:
     * {@code omegaModel} tracks delayed clipped input {@code uDelayed - dHat} through the
     * parametric steady-state model, and {@code dHat} absorbs velocity residuals with pole
     * frequency {@code omegaO = 1 / tauDobSec}. Sub-steps internally when {@code dt > 0.2*tau}
     * for unconditional stability across 20 Hz .. 1 kHz loop rates.
     */
    private void updateEsoDob(double dtSec, double uDelayed, double measOmegaDegS, double tau, double rpm) {
        // Freeze disturbance adaptation while deadband-jump actuator is parked at rest with 0 command
        if (inDeadbandHold && Math.abs(uDelayed) < 1e-4 && Math.abs(measOmegaDegS) < 3.0) {
            omegaModel = measOmegaDegS;
            return;
        }

        double tauDob = Math.max(0.030, cfg.tauDobSec);
        double omegaO = 1.0 / tauDob;
        double l1 = Math.max(0.0, 2.0 * omegaO - (1.0 / tau));

        double refSpeed = Math.max(Math.max(Math.abs(measOmegaDegS), Math.abs(omegaModel)), 30.0);
        double dirSign = (Math.abs(omegaModel) > 1.0) ? omegaModel : ((Math.abs(uDelayed) > 1e-4) ? uDelayed : 1.0);
        double kvLocal = clamp(cfg.ffModel.localKv(Math.copySign(refSpeed, dirSign), rpm), 1e-4, 0.020);
        double l2 = (omegaO * omegaO) * kvLocal * tau;

        // Sub-step for exact stability at low FTC loop rates (20-50 Hz)
        int subSteps = Math.max(1, (int) Math.ceil(dtSec / Math.min(0.20 * tau, 0.005)));
        double h = dtSec / subSteps;
        for (int s = 0; s < subSteps; s++) {
            double uEff = uDelayed - dHat;
            double omegaEq = cfg.ffModel.steadySpeedForPower(uEff, rpm);
            double alphaModel = (omegaEq - omegaModel) / tau;
            double eObs = measOmegaDegS - omegaModel;
            omegaModel += (alphaModel + l1 * eObs) * h;
            dHat = clamp(dHat - l2 * eObs * h, -cfg.dMax, cfg.dMax);
        }
    }

    private void pushHistory(double u12V, double dtSec) {
        histU[histHead] = u12V;
        histDt[histHead] = dtSec;
        histHead = (histHead + 1) % HIST_CAP;
        if (histCount < HIST_CAP) {
            histCount++;
        }
    }

    private int ringIndexFromNewest(int offsetFromNewest) {
        int idx = histHead - 1 - offsetFromNewest;
        if (idx < 0) idx += HIST_CAP;
        return idx;
    }

    private double lookupDelayedU(double delaySec) {
        if (histCount == 0) return 0.0;
        if (delaySec <= 1e-6) return histU[ringIndexFromNewest(0)];
        double acc = 0.0;
        for (int k = 0; k < histCount; k++) {
            int idx = ringIndexFromNewest(k);
            acc += histDt[idx];
            if (acc >= delaySec) {
                return histU[idx];
            }
        }
        // Buffer hasn't filled past delaySec yet -> turret hadn't received command L seconds ago
        return 0.0;
    }

    // =========================================================================
    // Telemetry & Diagnostic Getters
    // =========================================================================

    public double dHat() { return dHat; }
    public double omegaModel() { return omegaModel; }
    public double thetaPred() { return lastThetaPred; }
    public double omegaPred() { return lastOmegaPred; }
    public double thetaRefPred() { return lastThetaRefPred; }
    public double omegaCmd() { return lastOmegaCmd; }
    public double lastUff() { return lastUff; }
    public double lastUfb() { return lastUfb; }
    public double lastU12V() { return lastU12V; }
    public double lastUMotor() { return lastUMotor; }
    public double lastClampedTarget() { return lastClampedTarget; }
    public boolean isInDeadbandHold() { return inDeadbandHold; }
    public boolean isStalled() { return stalled; }
    public double stallTimerSec() { return stallTimerSec; }
    /** True when the 1.0 s DOB fault alert is active (sustained tracking error with high disturbance). */
    public boolean isFaultAlertActive() { return faultAlertActive; }
    public double faultAlertTimerSec() { return faultAlertTimerSec; }
    public boolean isEmergencyLimitTripped() { return emergencyLimitTripped; }

    public boolean isOnTarget(double measAngleDeg, double measOmegaDegS) {
        return Math.abs(lastClampedTarget - measAngleDeg) <= cfg.onTargetTolDeg
                && Math.abs(measOmegaDegS) <= 25.0;
    }

    // =========================================================================
    // Minimal Zero-Dependency JSON Parsing Helpers
    // =========================================================================

    private static String extractObjectBlock(String json, String key) {
        String token = "\"" + key + "\"";
        int idx = json.indexOf(token);
        if (idx < 0) return null;
        int colon = json.indexOf(':', idx + token.length());
        if (colon < 0) return null;
        int open = json.indexOf('{', colon);
        if (open < 0) return null;
        int depth = 0;
        for (int i = open; i < json.length(); i++) {
            char ch = json.charAt(i);
            if (ch == '{') depth++;
            else if (ch == '}') {
                depth--;
                if (depth == 0) {
                    return json.substring(open, i + 1);
                }
            }
        }
        return null;
    }

    private static String stripObjectBlock(String json, String key) {
        String token = "\"" + key + "\"";
        int idx = json.indexOf(token);
        if (idx < 0) return json;
        int colon = json.indexOf(':', idx + token.length());
        if (colon < 0) return json;
        int open = json.indexOf('{', colon);
        if (open < 0) return json;
        int depth = 0;
        for (int i = open; i < json.length(); i++) {
            char ch = json.charAt(i);
            if (ch == '{') depth++;
            else if (ch == '}') {
                depth--;
                if (depth == 0) {
                    return json.substring(0, idx) + json.substring(i + 1);
                }
            }
        }
        return json;
    }

    private static String readRawValue(String json, String key) {
        String token = "\"" + key + "\"";
        int idx = json.indexOf(token);
        if (idx < 0) return null;
        int colon = json.indexOf(':', idx + token.length());
        if (colon < 0) return null;
        int start = colon + 1;
        while (start < json.length() && Character.isWhitespace(json.charAt(start))) start++;
        if (start >= json.length()) return null;
        if (json.charAt(start) == '"') {
            int end = json.indexOf('"', start + 1);
            return end > start ? json.substring(start + 1, end) : null;
        }
        int end = start;
        while (end < json.length()) {
            char ch = json.charAt(end);
            if (ch == ',' || ch == '}' || ch == '\n' || ch == '\r') break;
            end++;
        }
        return json.substring(start, end).trim();
    }

    private static double readDouble(String json, String key, double fallback) {
        String raw = readRawValue(json, key);
        if (raw == null || raw.isEmpty()) return fallback;
        try {
            double v = Double.parseDouble(raw);
            return Double.isFinite(v) ? v : fallback;
        } catch (NumberFormatException e) {
            return fallback;
        }
    }

    private static boolean readBoolean(String json, String key, boolean fallback) {
        String raw = readRawValue(json, key);
        if (raw == null) return fallback;
        if ("true".equalsIgnoreCase(raw)) return true;
        if ("false".equalsIgnoreCase(raw)) return false;
        return fallback;
    }

    private static String readString(String json, String key, String fallback) {
        String raw = readRawValue(json, key);
        return (raw != null && !raw.isEmpty()) ? raw : fallback;
    }

    private static ActuatorType parseActuatorType(String s, ActuatorType fallback) {
        if (s == null) return fallback;
        try {
            return ActuatorType.valueOf(s.trim().toUpperCase(Locale.US));
        } catch (IllegalArgumentException e) {
            return fallback;
        }
    }

    private static TurretFfModel.ModelType parseModelType(String s, TurretFfModel.ModelType fallback) {
        if (s == null) return fallback;
        try {
            return TurretFfModel.ModelType.valueOf(s.trim().toUpperCase(Locale.US));
        } catch (IllegalArgumentException e) {
            return fallback;
        }
    }

    private static double safeFinite(double v, double fallback) {
        return Double.isFinite(v) ? v : fallback;
    }

    private static double clamp(double v, double lo, double hi) {
        if (v < lo) return lo;
        if (v > hi) return hi;
        return v;
    }
}
