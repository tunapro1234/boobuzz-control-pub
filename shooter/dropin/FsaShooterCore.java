package org.firstinspires.ftc.teamcode;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;

/**
 * Pure-Java flywheel controller core (zero FTC / Android dependencies):
 *   - 12 V-normalized Feedforward (kS + kV * targetRpm) + Quad-PI (kP, kQ, kI with iZone, +/-0.10 cap,
 *     anti-windup, and offset-free distU fed into FSA)
 *   - Causal Finite-Spectrum-Assignment (FSA) time-indexed dead-time predictor (HIST_CAP = 256,
 *     centered delayed observation lookup, dt-invariant across 20-120+ Hz)
 *   - Generalized dt-invariant 10-state Erlang HMM (S0, B1..B4, R1..R2, F1..F3) with Poisson
 *     transitions, high-Hz (<20 ms) sample bucketing, 12 V-normalized KF residual, severe-fault
 *     sustained-drag reclassification (> max(0.30, 3.5*tBall)), and 2.0 s healthy auto-clear
 *   - Causal DelayAligned_DuBall + EarlyFut ball queue correction with physics auto ball-drop
 *     clip(0.024 * b0Eff, 45, 260) (default ON: ballDetectionEnabled = true)
 *   - RecoveryFSA fault auto-repair (uBias + b0Hat 1D RLS, default ON after 1.0 s confirmation:
 *     faultAutoRepairEnabled = true, faultConfirmSec = 1.0) + driver manual override enableFaultRepairNow()
 *   - 16-bit signed REV Hub velocity wrap-around expander with cold-start wrap-lock fix
 */
public final class FsaShooterCore {
    public static final String DEFAULT_JSON_PATH = "/sdcard/FIRST/tunar/shooter_tunar.json";
    public static final int SCHEMA_VERSION = 1;

    private static final double DEFAULT_NOMINAL_VOLTAGE = 12.0;
    private static final double DEFAULT_MIN_VOLTAGE = 9.0;
    private static final double DEFAULT_MAX_VOLTAGE = 14.0;
    private static final double VELOCITY_WRAP = 65536.0;
    private static final double WRAP_SKIP_THRESH = 28000.0;
    private static final double KV_REF = 0.00040;
    private static final int HIST_CAP = 256; // >2.0 s even at 120 Hz
    private static final double D_TAU_SEC = 0.06;
    private static final double D_MAX_POWER = 0.25;
    private static final double BALL_INHIBIT_SEC = 0.45;

    public enum Mode { OFF, VELOCITY, OPEN_LOOP }

    /** All plant, controller, ball-detector, and fault-guard parameters (pure Java with zero-dependency JSON I/O). */
    public static final class Config {
        public int schemaVersion = SCHEMA_VERSION;

        // Plant & FSA gains (12 V-equivalent units: u = power * V / nominalVoltage)
        public double kS = 0.15;
        public double kV = 0.00025;
        public double kP = 0.0018;
        public double kI = 0.0005;
        public double kQ = 0.00014;
        public double qDeadzoneRpm = 0.0;
        public double kD = 0.0;
        public double bangBandRpm = 0.0;
        public double iZoneRpm = 30.0;
        public double iResetRpm = 120.0;
        public double deadTimeSec = 0.055;
        public double plantAccel = 3500.0;
        public double coastTauSec = 0.80;
        public double rpmFilterTauSec = 0.028;
        public double rpmFilterAlpha = 0.6;
        public boolean useLegacyRpmAlpha = false;
        public double readyToleranceRpm = 25.0;
        public double readySettleSec = 0.040;
        public double maxRpm = 6000.0;
        public boolean allowNegativePower = false;

        // Voltage compensation
        public double nominalVoltage = DEFAULT_NOMINAL_VOLTAGE;
        public double minCompVoltage = DEFAULT_MIN_VOLTAGE;
        public double maxCompVoltage = DEFAULT_MAX_VOLTAGE;
        public boolean ffVoltageComp = true;
        public boolean fullVoltageComp = false;

        // Encoder geometry
        public double ticksPerRev = 28.0;
        public double wheelPerEncoder = 1.0;
        public boolean encoderReversed = false;

        // Generalized ball-impact & HMM parameters (auto-populated by ShooterTunar / BallTunar)
        public double noiseStdRpm = 14.5;
        /** Expected RPM drop per ball; <= 0 auto-estimates from plant inertia (0.024 * plantAccel). */
        public double expectedBallDropRpm = 0.0;
        /** Calibration RPM where expectedBallDropRpm was measured; <= 0 disables RPM scaling. */
        public double ballDropCalibRpm = 0.0;
        public double ballDurationSec = 0.080;

        // Feature switches
        public boolean ballDetectionEnabled = true;     // DEFAULT ON
        public boolean faultAutoRepairEnabled = true;   // DEFAULT ON (engages after faultConfirmSec = 1.0 s)
        public double faultConfirmSec = 1.0;

        public String loadStatus = "defaults";

        public String loadStatus() {
            return loadStatus;
        }

        public boolean isLoadedFromJson() {
            return loadStatus != null && loadStatus.startsWith("loaded");
        }

        public Config copy() {
            Config c = new Config();
            c.schemaVersion = schemaVersion;
            c.kS = kS;
            c.kV = kV;
            c.kP = kP;
            c.kI = kI;
            c.kQ = kQ;
            c.qDeadzoneRpm = qDeadzoneRpm;
            c.kD = kD;
            c.bangBandRpm = bangBandRpm;
            c.iZoneRpm = iZoneRpm;
            c.iResetRpm = iResetRpm;
            c.deadTimeSec = deadTimeSec;
            c.plantAccel = plantAccel;
            c.coastTauSec = coastTauSec;
            c.rpmFilterTauSec = rpmFilterTauSec;
            c.rpmFilterAlpha = rpmFilterAlpha;
            c.useLegacyRpmAlpha = useLegacyRpmAlpha;
            c.readyToleranceRpm = readyToleranceRpm;
            c.readySettleSec = readySettleSec;
            c.maxRpm = maxRpm;
            c.allowNegativePower = allowNegativePower;
            c.nominalVoltage = nominalVoltage;
            c.minCompVoltage = minCompVoltage;
            c.maxCompVoltage = maxCompVoltage;
            c.ffVoltageComp = ffVoltageComp;
            c.fullVoltageComp = fullVoltageComp;
            c.ticksPerRev = ticksPerRev;
            c.wheelPerEncoder = wheelPerEncoder;
            c.encoderReversed = encoderReversed;
            c.noiseStdRpm = noiseStdRpm;
            c.expectedBallDropRpm = expectedBallDropRpm;
            c.ballDropCalibRpm = ballDropCalibRpm;
            c.ballDurationSec = ballDurationSec;
            c.ballDetectionEnabled = ballDetectionEnabled;
            c.faultAutoRepairEnabled = faultAutoRepairEnabled;
            c.faultConfirmSec = faultConfirmSec;
            c.loadStatus = loadStatus;
            return c;
        }

        /** Zero-dependency JSON serializer for all 21 Tunar parameters plus schemaVersion. */
        public String toJson() {
            StringBuilder sb = new StringBuilder(768);
            sb.append("{\n");
            sb.append("  \"schemaVersion\": ").append(schemaVersion).append(",\n");
            sb.append("  \"kS\": ").append(fmtJsonDouble(kS)).append(",\n");
            sb.append("  \"kV\": ").append(fmtJsonDouble(kV)).append(",\n");
            sb.append("  \"kP\": ").append(fmtJsonDouble(kP)).append(",\n");
            sb.append("  \"kI\": ").append(fmtJsonDouble(kI)).append(",\n");
            sb.append("  \"kQ\": ").append(fmtJsonDouble(kQ)).append(",\n");
            sb.append("  \"qDeadzoneRpm\": ").append(fmtJsonDouble(qDeadzoneRpm)).append(",\n");
            sb.append("  \"iZoneRpm\": ").append(fmtJsonDouble(iZoneRpm)).append(",\n");
            sb.append("  \"deadTimeSec\": ").append(fmtJsonDouble(deadTimeSec)).append(",\n");
            sb.append("  \"plantAccel\": ").append(fmtJsonDouble(plantAccel)).append(",\n");
            sb.append("  \"coastTauSec\": ").append(fmtJsonDouble(coastTauSec)).append(",\n");
            sb.append("  \"rpmFilterTauSec\": ").append(fmtJsonDouble(rpmFilterTauSec)).append(",\n");
            sb.append("  \"readyToleranceRpm\": ").append(fmtJsonDouble(readyToleranceRpm)).append(",\n");
            sb.append("  \"readySettleSec\": ").append(fmtJsonDouble(readySettleSec)).append(",\n");
            sb.append("  \"maxRpm\": ").append(fmtJsonDouble(maxRpm)).append(",\n");
            sb.append("  \"noiseStdRpm\": ").append(fmtJsonDouble(noiseStdRpm)).append(",\n");
            sb.append("  \"expectedBallDropRpm\": ").append(fmtJsonDouble(expectedBallDropRpm)).append(",\n");
            sb.append("  \"ballDropCalibRpm\": ").append(fmtJsonDouble(ballDropCalibRpm)).append(",\n");
            sb.append("  \"ballDurationSec\": ").append(fmtJsonDouble(ballDurationSec)).append(",\n");
            sb.append("  \"ballDetectionEnabled\": ").append(ballDetectionEnabled).append(",\n");
            sb.append("  \"faultAutoRepairEnabled\": ").append(faultAutoRepairEnabled).append(",\n");
            sb.append("  \"faultConfirmSec\": ").append(fmtJsonDouble(faultConfirmSec)).append("\n");
            sb.append("}\n");
            return sb.toString();
        }
    }

    /**
     * Zero-dependency strict JSON parser: requires valid core keys ({@code schemaVersion},
     * {@code kS}, {@code kV}, {@code kP}, {@code plantAccel}) and valid physical bounds;
     * rejects empty {@code {}} or corrupt payloads by returning defaults with
     * {@code "parse error ... -> defaults"}.
     */
    public static Config fromJson(String json) {
        Config c = new Config();
        if (json == null || json.trim().isEmpty()) {
            c.loadStatus = "empty json -> defaults";
            return c;
        }
        String trimmed = json.trim();
        if (!trimmed.startsWith("{") || !trimmed.endsWith("}")) {
            c.loadStatus = "parse error (invalid json object) -> defaults";
            return c;
        }
        try {
            // Core keys must be explicitly present and valid so empty/corrupt JSON never wipes calibrated defaults
            Integer schemaVer = readRequiredJsonInt(trimmed, "schemaVersion");
            Double kS = readRequiredJsonDouble(trimmed, "kS");
            Double kV = readRequiredJsonDouble(trimmed, "kV");
            Double kP = readRequiredJsonDouble(trimmed, "kP");
            Double plantAccel = readRequiredJsonDouble(trimmed, "plantAccel");
            if (schemaVer == null || schemaVer != SCHEMA_VERSION
                    || kS == null || kS < 0.0
                    || kV == null || kV <= 0.0
                    || kP == null || kP < 0.0
                    || plantAccel == null || plantAccel <= 0.0) {
                Config def = new Config();
                def.loadStatus = "parse error (missing or invalid core keys) -> defaults";
                return def;
            }

            c.schemaVersion = schemaVer;
            c.kS = kS;
            c.kV = kV;
            c.kP = kP;
            c.kI = readJsonDouble(trimmed, "kI", c.kI);
            c.kQ = readJsonDouble(trimmed, "kQ", c.kQ);
            c.qDeadzoneRpm = readJsonDouble(trimmed, "qDeadzoneRpm", c.qDeadzoneRpm);
            c.iZoneRpm = readJsonDouble(trimmed, "iZoneRpm", c.iZoneRpm);
            c.deadTimeSec = readJsonDouble(trimmed, "deadTimeSec", c.deadTimeSec);
            c.plantAccel = plantAccel;
            c.coastTauSec = readJsonDouble(trimmed, "coastTauSec", c.coastTauSec);
            c.rpmFilterTauSec = readJsonDouble(trimmed, "rpmFilterTauSec", c.rpmFilterTauSec);
            c.readyToleranceRpm = readJsonDouble(trimmed, "readyToleranceRpm", c.readyToleranceRpm);
            c.readySettleSec = readJsonDouble(trimmed, "readySettleSec", c.readySettleSec);
            c.maxRpm = readJsonDouble(trimmed, "maxRpm", c.maxRpm);
            c.noiseStdRpm = readJsonDouble(trimmed, "noiseStdRpm", c.noiseStdRpm);
            c.expectedBallDropRpm = readJsonDouble(trimmed, "expectedBallDropRpm", c.expectedBallDropRpm);
            c.ballDropCalibRpm = readJsonDouble(trimmed, "ballDropCalibRpm", c.ballDropCalibRpm);
            c.ballDurationSec = readJsonDouble(trimmed, "ballDurationSec", c.ballDurationSec);
            c.ballDetectionEnabled = readJsonBoolean(trimmed, "ballDetectionEnabled", c.ballDetectionEnabled);
            c.faultAutoRepairEnabled = readJsonBoolean(trimmed, "faultAutoRepairEnabled", c.faultAutoRepairEnabled);
            c.faultConfirmSec = readJsonDouble(trimmed, "faultConfirmSec", c.faultConfirmSec);

            if (c.deadTimeSec < 0.0 || c.coastTauSec <= 0.0 || c.faultConfirmSec <= 0.0 || c.qDeadzoneRpm < 0.0) {
                Config def = new Config();
                def.loadStatus = "parse error (invalid physical bounds) -> defaults";
                return def;
            }
            c.loadStatus = "loaded";
        } catch (Exception e) {
            Config def = new Config();
            def.loadStatus = "parse error (" + e.getMessage() + ") -> defaults";
            return def;
        }
        return c;
    }

    /** Atomic JSON file save via sibling .tmp write + fsync + renameTo (with overwrite fallback). */
    public static boolean saveToFile(String path, Config cfg) {
        if (cfg == null) return false;
        File target = new File(path != null ? path : DEFAULT_JSON_PATH);
        File parent = target.getParentFile();
        if (parent != null && !parent.exists() && !parent.mkdirs() && !parent.exists()) {
            return false;
        }
        String payload = cfg.toJson();
        File tmp = new File(target.getPath() + ".tmp");
        if (!writeUtf8(tmp, payload)) {
            return false;
        }
        if (tmp.renameTo(target)) {
            return true;
        }
        if (target.exists() && target.delete() && tmp.renameTo(target)) {
            return true;
        }
        if (writeUtf8(target, payload)) {
            if (!tmp.delete()) {
                // Best-effort cleanup of temp file
            }
            return true;
        }
        return false;
    }

    /** Loads a Config from disk, safely returning defaults with diagnostic loadStatus if missing or corrupt. */
    public static Config loadFromFile(String path) {
        File f = new File(path != null ? path : DEFAULT_JSON_PATH);
        if (!f.exists() || !f.isFile()) {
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

    private static boolean writeUtf8(File file, String content) {
        try (FileOutputStream fos = new FileOutputStream(file);
             OutputStreamWriter w = new OutputStreamWriter(fos, StandardCharsets.UTF_8)) {
            w.write(content);
            w.flush();
            try {
                fos.getFD().sync();
            } catch (Exception ignored) {
                // Best-effort fsync
            }
            return true;
        } catch (Exception e) {
            return false;
        }
    }

    private static String fmtJsonDouble(double v) {
        if (!Double.isFinite(v)) return "0.0";
        return Double.toString(v);
    }

    private static String readJsonRawValue(String json, String key) {
        String token = "\"" + key + "\"";
        int from = 0;
        while (from < json.length()) {
            int idx = json.indexOf(token, from);
            if (idx < 0) return null;
            int pos = idx + token.length();
            while (pos < json.length() && Character.isWhitespace(json.charAt(pos))) pos++;
            if (pos < json.length() && json.charAt(pos) == ':') {
                int start = pos + 1;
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
            from = pos;
        }
        return null;
    }

    private static Double readRequiredJsonDouble(String json, String key) {
        String raw = readJsonRawValue(json, key);
        if (raw == null || raw.isEmpty()) return null;
        try {
            double v = Double.parseDouble(raw);
            return Double.isFinite(v) ? v : null;
        } catch (NumberFormatException e) {
            return null;
        }
    }

    private static Integer readRequiredJsonInt(String json, String key) {
        String raw = readJsonRawValue(json, key);
        if (raw == null || raw.isEmpty()) return null;
        try {
            return Integer.parseInt(raw);
        } catch (NumberFormatException e) {
            return null;
        }
    }

    private static double readJsonDouble(String json, String key, double fallback) {
        String raw = readJsonRawValue(json, key);
        if (raw == null || raw.isEmpty()) return fallback;
        try {
            double v = Double.parseDouble(raw);
            return Double.isFinite(v) ? v : fallback;
        } catch (NumberFormatException e) {
            return fallback;
        }
    }

    private static boolean readJsonBoolean(String json, String key, boolean fallback) {
        String raw = readJsonRawValue(json, key);
        if (raw == null) return fallback;
        if ("true".equalsIgnoreCase(raw)) return true;
        if ("false".equalsIgnoreCase(raw)) return false;
        return fallback;
    }

    private Config cfg = new Config();

    // ---- Core state
    private Mode mode = Mode.OFF;
    private double targetRpm, openLoopPower, rpm, rawRpm, predictedRpm, power, lastBoostApplied;
    private int ticks;
    private double batteryV = DEFAULT_NOMINAL_VOLTAGE;
    private double simClockSec = 0.0;
    private double integ, integTarget = Double.NaN, dFiltRpm = Double.NaN;
    private double readyInBandSec, healthyInBandSec;
    private double sinceTargetChangeSec = 0.0, lastTargetForTransition = 0.0;
    private boolean reachedTargetOnce = false;
    private double lastB0Nom = 3500.0;

    // 16-bit REV Hub velocity wrap-around expander
    private int encPrevPos;
    private double encPrevSec = Double.NaN, encPosVel;

    // Time-indexed ring buffers (0 heap allocations per loop)
    private final double[] histU = new double[HIST_CAP];
    private final double[] obsU = new double[HIST_CAP];
    private final double[] histP = new double[HIST_CAP];
    private final double[] histDt = new double[HIST_CAP];
    private int histHead, histCount;

    // Generalized dt-invariant 10-state Erlang HMM (S0, B1..B4, R1..R2, F1..F3)
    private final double[] hmm = new double[10];
    private final double[] hmmPred = new double[10];
    private final double[] hmmLog = new double[10];
    private final double[] hmmMean = new double[10];
    private final double[] hmmVar = new double[10];
    private boolean detInit;
    private double kfW, kfP = 225.0, rEstVar = 210.25, dFaultEst = 315.0;
    private double pBall, pFault, pFaultRegime, ballCooldown, ballInhibitSec, ballSustainedSec, faultTimerSec;
    private boolean ballArmed = true, justShot, faultConfirmed, manualFaultRepair;
    private boolean simplePidfMode = false;
    private double recInteg = 0.0;
    private boolean lastNonBall = true;
    private int shotCount;

    // High-Hz (<20 ms) HMM bucket accumulators + delay-aligned ball stamp state
    private double hmmAccDt, hmmAccRaw, hmmAccU, hmmAccP;
    private int hmmAccN;
    private boolean hmmAccFeeding;
    private double lastYDrop, lastHmmDt, lastDuRaw;

    // Filtered acceleration estimator (>=30 ms window) + RecoveryFSA (uBias, b0Hat) RLS accumulator
    private double accelStartRpm, accelAccDt, aFiltEst;
    private boolean accelWinInit;
    private double uBias, uBiasSmooth, b0Hat = 3500.0, pB0 = 1575.0 * 1575.0;
    private double rlsStartRaw, rlsStartFilt, rlsAccDt, rlsAccU, rlsMinP;
    private boolean rlsWinInit, rlsAllNonBall;
    private double delU, delP;

    public FsaShooterCore() {
        resetController();
    }

    public FsaShooterCore(Config config) {
        setConfig(config);
        resetController();
    }

    public FsaShooterCore setConfig(Config config) {
        this.cfg = (config != null) ? config : new Config();
        double b0Nom = Math.max(200.0, this.cfg.plantAccel);
        this.lastB0Nom = b0Nom;
        this.b0Hat = b0Nom;
        this.pB0 = Math.pow(0.45 * b0Nom, 2);
        this.dFaultEst = Math.max(180.0, 0.09 * b0Nom);
        this.rEstVar = Math.pow(Math.max(3.0, this.cfg.noiseStdRpm), 2);
        return this;
    }

    public Config config() { return cfg; }

    public FsaShooterCore setBallDetectionEnabled(boolean enabled) {
        cfg.ballDetectionEnabled = enabled;
        return this;
    }

    public FsaShooterCore setFaultAutoRepairEnabled(boolean enabled) {
        cfg.faultAutoRepairEnabled = enabled;
        return this;
    }

    /** Driver-triggered override: engages RecoveryFSA (uBias + b0Hat) repair when a fault is confirmed. */
    public void enableFaultRepairNow() { manualFaultRepair = true; }
    public void disableFaultRepairNow() { manualFaultRepair = false; }

    /**
     * Enables or disables Total Recovery simple measured-RPM PIDF mode (bypasses FSA predictor,
     * HMM, and RecoveryFSA). Cleanly resets recovery integrator and inactive state on mode change.
     */
    public void setSimplePidfMode(boolean enabled) {
        if (this.simplePidfMode == enabled) return;
        this.simplePidfMode = enabled;
        recInteg = 0.0;
        clearInactiveState();
    }

    /** True when running in Total Recovery simple measured-RPM PIDF mode. */
    public boolean isSimplePidfMode() {
        return simplePidfMode;
    }

    // ---- Commands
    public void setTargetRpm(double target) {
        targetRpm = clip(target, 0.0, cfg.maxRpm);
        mode = targetRpm > 0.0 ? Mode.VELOCITY : Mode.OFF;
    }

    public void setOpenLoopPower(double p) {
        openLoopPower = clip(p, -1.0, 1.0);
        mode = Mode.OPEN_LOOP;
    }

    public void stop() {
        targetRpm = 0.0;
        openLoopPower = 0.0;
        mode = Mode.OFF;
        resetController();
    }

    public void resetController() {
        double b0Nom = Math.max(200.0, cfg.plantAccel);
        lastB0Nom = b0Nom;
        integ = 0.0;
        recInteg = 0.0;
        integTarget = Double.NaN;
        dFiltRpm = Double.NaN;
        readyInBandSec = 0.0;
        healthyInBandSec = 0.0;
        lastBoostApplied = 0.0;
        histHead = 0;
        histCount = 0;
        detInit = false;
        pBall = 0.0;
        pFault = 0.0;
        pFaultRegime = 0.0;
        ballCooldown = 0.0;
        ballInhibitSec = 0.0;
        ballSustainedSec = 0.0;
        faultTimerSec = 0.0;
        ballArmed = true;
        justShot = false;
        faultConfirmed = false;
        lastNonBall = true;
        uBias = 0.0;
        uBiasSmooth = 0.0;
        b0Hat = b0Nom;
        pB0 = Math.pow(0.45 * b0Nom, 2);
        dFaultEst = Math.max(180.0, 0.09 * b0Nom);
        rEstVar = Math.pow(Math.max(3.0, cfg.noiseStdRpm), 2);
        lastYDrop = 0.0;
        lastHmmDt = 0.0;
        lastDuRaw = 0.0;
        reachedTargetOnce = false;
        sinceTargetChangeSec = 0.0;
        lastTargetForTransition = 0.0;
        resetHmmBucket();
        resetAccelAndRlsWindows();
        for (int i = 0; i < 10; i++) hmm[i] = 0.0;
        hmm[0] = 0.99;
        hmm[7] = 0.01;
    }

    private void resetHmmBucket() {
        hmmAccDt = 0.0;
        hmmAccRaw = 0.0;
        hmmAccU = 0.0;
        hmmAccP = 0.0;
        hmmAccN = 0;
        hmmAccFeeding = false;
    }

    private void resetAccelAndRlsWindows() {
        accelWinInit = false;
        accelAccDt = 0.0;
        aFiltEst = 0.0;
        rlsWinInit = false;
        rlsAccDt = 0.0;
        rlsAccU = 0.0;
        rlsMinP = 1.0;
        rlsAllNonBall = false;
    }

    /** Pure read-only preview of the filtered wheel RPM that the next update() call will compute. */
    public double peekFilteredRpm(int encPos, double hubVelTicksPerSec, double dtSec, double nowSec) {
        double dt = Double.isFinite(dtSec) ? Math.min(0.10, Math.max(0.0, dtSec)) : 0.0;
        double hubVel = Double.isFinite(hubVelTicksPerSec) ? hubVelTicksPerSec : 0.0;
        double velTicks = previewExpandVelocity(encPos, hubVel, nowSec);
        double tpr = Math.max(1.0, cfg.ticksPerRev);
        double ratio = cfg.wheelPerEncoder > 0.0 ? cfg.wheelPerEncoder : 1.0;
        double nextRaw = (cfg.encoderReversed ? -1.0 : 1.0) * velTicks * 60.0 / tpr * ratio;
        if (cfg.rpmFilterTauSec > 0.0) {
            if (dt > 0.0 && dt < 0.10) {
                return rpm + (dt / (cfg.rpmFilterTauSec + dt)) * (nextRaw - rpm);
            }
            return nextRaw;
        } else if (cfg.useLegacyRpmAlpha) {
            return cfg.rpmFilterAlpha * nextRaw + (1.0 - cfg.rpmFilterAlpha) * rpm;
        }
        return nextRaw;
    }

    private double previewExpandVelocity(int encPos, double hubVel, double nowSec) {
        double maxPossibleTicksPerSec = (cfg.maxRpm / Math.max(0.05, cfg.wheelPerEncoder))
                * Math.max(1.0, cfg.ticksPerRev) / 60.0;
        if (maxPossibleTicksPerSec < WRAP_SKIP_THRESH
                && Math.abs(hubVel) < WRAP_SKIP_THRESH && Math.abs(encPosVel) < WRAP_SKIP_THRESH) {
            return hubVel;
        }
        double el = nowSec - encPrevSec;
        double posVel = encPosVel;
        if (Double.isNaN(el) || el < 0.0 || el > 0.25) {
            posVel = hubVel;
        } else if (el >= 0.050) {
            double rawPosVel = (encPos - encPrevPos) / el;
            if (Math.abs(rawPosVel - posVel) > 0.5 * VELOCITY_WRAP) {
                posVel = rawPosVel;
            } else {
                posVel = 0.70 * rawPosVel + 0.30 * posVel;
            }
        }
        return hubVel + VELOCITY_WRAP * Math.round((posVel - hubVel) / VELOCITY_WRAP);
    }

    /** Deterministic-dt update for off-robot simulations & desk tests. Returns commanded motor power. */
    public double update(int encPos, double hubVelTicksPerSec, double batteryVoltage,
                         boolean feeding, double dtSec) {
        double dt = Double.isFinite(dtSec) ? Math.min(0.10, Math.max(0.0, dtSec)) : 0.0;
        simClockSec += dt;
        return update(encPos, hubVelTicksPerSec, batteryVoltage, feeding, dt, simClockSec, -1.0, 0.0);
    }

    /** Standard update with caller-supplied monotonic clock (seconds). Returns commanded motor power. */
    public double update(int encPos, double hubVelTicksPerSec, double batteryVoltage,
                         boolean feeding, double dtSec, double nowSec) {
        return update(encPos, hubVelTicksPerSec, batteryVoltage, feeding, dtSec, nowSec, -1.0, 0.0);
    }

    /**
     * Full update with optional legacy P override (kPOverride >= 0) and extra feed-boost power.
     * Passing kPOverride < 0 and extraPower == 0 executes the exact standard FSA + HMM law.
     */
    public double update(int encPos, double hubVelTicksPerSec, double batteryVoltage,
                         boolean feeding, double dtSec, double nowSec,
                         double kPOverride, double extraPower) {
        double dt = Double.isFinite(dtSec) ? Math.min(0.10, Math.max(0.0, dtSec)) : 0.0;
        double hubVel = Double.isFinite(hubVelTicksPerSec) ? hubVelTicksPerSec : 0.0;
        double kpOvr = Double.isFinite(kPOverride) ? kPOverride : -1.0;
        double extraPwr = Double.isFinite(extraPower) ? extraPower : 0.0;
        double nomV = cfg.nominalVoltage > 1.0 ? cfg.nominalVoltage : DEFAULT_NOMINAL_VOLTAGE;
        if (Double.isFinite(batteryVoltage) && batteryVoltage > 1.0 && batteryVoltage < 20.0) {
            batteryV = batteryVoltage;
        } else if (!Double.isFinite(batteryV) || batteryV <= 1.0) {
            batteryV = nomV;
        }
        double vRaw = (Double.isFinite(batteryVoltage) && batteryVoltage > 1.0) ? batteryVoltage : nomV;
        double vComp = clip(batteryV, cfg.minCompVoltage, cfg.maxCompVoltage);

        // 1. Encoder velocity (with conditional 16-bit REV Hub wrap expansion) + RPM filter
        ticks = encPos;
        double velTicks = expandVelocity(encPos, hubVel, nowSec);
        double tpr = Math.max(1.0, cfg.ticksPerRev);
        double ratio = cfg.wheelPerEncoder > 0.0 ? cfg.wheelPerEncoder : 1.0;
        rawRpm = (cfg.encoderReversed ? -1.0 : 1.0) * velTicks * 60.0 / tpr * ratio;
        if (cfg.rpmFilterTauSec > 0.0) {
            if (dt > 0.0 && dt < 0.10) {
                rpm += (dt / (cfg.rpmFilterTauSec + dt)) * (rawRpm - rpm);
            } else {
                rpm = rawRpm;
            }
        } else if (cfg.useLegacyRpmAlpha) {
            rpm = cfg.rpmFilterAlpha * rawRpm + (1.0 - cfg.rpmFilterAlpha) * rpm;
        } else {
            rpm = rawRpm;
        }

        // Optional legacy derivative-on-measurement (0 when kD == 0)
        double dTerm = 0.0;
        if (Double.isNaN(dFiltRpm) || dt <= 0.0 || dt >= 0.10) {
            dFiltRpm = rawRpm;
        } else {
            double prevD = dFiltRpm;
            dFiltRpm += (dt / (D_TAU_SEC + dt)) * (rawRpm - dFiltRpm);
            if (cfg.kD > 0.0) {
                double dRpmDt = (dFiltRpm - prevD) / dt;
                dTerm = -clip(cfg.kD * dRpmDt, -D_MAX_POWER, D_MAX_POWER);
            }
        }

        justShot = false;
        lastBoostApplied = 0.0;
        double out;
        if (mode == Mode.VELOCITY) {
            double b0Nom = Math.max(200.0, cfg.plantAccel);
            if (!isFaultRepairActive() && Math.abs(b0Nom - lastB0Nom) > 1e-6) {
                lastB0Nom = b0Nom;
                b0Hat = b0Nom;
                pB0 = Math.pow(0.45 * b0Nom, 2);
                dFaultEst = Math.max(180.0, 0.09 * b0Nom);
            }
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
                accelStartRpm = rpm;
                accelAccDt = 0.0;
                accelWinInit = true;
                aFiltEst = 0.0;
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

            if (feeding) {
                ballInhibitSec = BALL_INHIBIT_SEC;
            } else {
                ballInhibitSec = Math.max(0.0, ballInhibitSec - dt);
            }

            boolean inBand = Math.abs(measErr) <= cfg.readyToleranceRpm;
            readyInBandSec = inBand ? Math.min(10.0, readyInBandSec + dt) : 0.0;

            if (simplePidfMode && targetRpm > 0.0) {
                // Total Recovery mode: bypass FSA predictor, HMM, and RecoveryFSA completely.
                predictedRpm = rpm;
                faultTimerSec = 0.0;
                pBall = 0.0;
                pFault = 0.0;
                pFaultRegime = 0.0;

                double iReset = cfg.iResetRpm > 0.0 ? cfg.iResetRpm : 120.0;
                if (Double.isNaN(integTarget) || Math.abs(targetRpm - integTarget) > iReset) {
                    recInteg = 0.0;
                }
                integTarget = targetRpm;

                double lo = cfg.allowNegativePower ? -1.0 : 0.0;
                double ff = cfg.kS * Math.signum(targetRpm) + cfg.kV * targetRpm;
                if (cfg.ffVoltageComp && !cfg.fullVoltageComp) {
                    ff *= (nomV / vComp);
                }
                double kPRec = Math.max(cfg.kP, 0.0018);
                double kIRec = Math.max(cfg.kI, 0.0025);
                double kDRec = 0.00004;

                double pTerm = kPRec * measErr;
                double iTermRec = kIRec * recInteg;
                double dTermRec = -clip(kDRec * aFiltEst, -D_MAX_POWER, D_MAX_POWER);
                double rawBase = ff + pTerm + iTermRec + dTermRec;
                double base = cfg.fullVoltageComp ? rawBase * nomV / vRaw : rawBase;
                double extra = cfg.fullVoltageComp ? extraPwr * nomV / vRaw : extraPwr;
                out = clip(base + extra, lo, 1.0);
                lastBoostApplied = out - clip(base, lo, 1.0);

                // Anti-windup: freeze when saturated in error direction, cap integral power at +/-0.40
                if (!(out >= 1.0 && measErr > 0.0) && !(out <= lo && measErr < 0.0)) {
                    double recLim = 0.40 / kIRec;
                    recInteg = clip(recInteg + measErr * dt, -recLim, recLim);
                }
                integ = recInteg;
            } else {
                boolean readyNow = isReady();
                if (readyNow || ballInhibitSec > 0.0 || targetRpm <= 100.0) {
                    faultTimerSec = 0.0;
                }

                double iReset = cfg.iResetRpm > 0.0 ? cfg.iResetRpm : 120.0;
                if (Double.isNaN(integTarget) || Math.abs(targetRpm - integTarget) > iReset) integ = 0.0;
                integTarget = targetRpm;

                // 2. Centered delayed-observation lookup + bucketed HMM_Duration & fault detector
                lookupDelayedObs(cfg.deadTimeSec, dt);
                double uEffCmd = power * vComp / nomV;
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
                        stepHmmAndFault(avgRaw, avgU, avgP, feedUse, reachedTargetOnce, readyNow, measErr, uEffCmd, hmmDt, nSamp);
                        firedHmm = true;
                    }
                }

                // Continuous healthy in-band tracking auto-clears faultConfirmed after 2.0 s
                if (inBand) {
                    healthyInBandSec = Math.min(10.0, healthyInBandSec + dt);
                    if (faultConfirmed && healthyInBandSec >= 2.0 && (!isFaultRepairActive() || uBiasSmooth < 0.02)) {
                        faultConfirmed = false;
                        faultTimerSec = 0.0;
                    }
                } else {
                    healthyInBandSec = 0.0;
                }

                // 3. Optional RecoveryFSA repair (only when confirmed AND enabled by config or driver button)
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
                double distU = (cfg.fullVoltageComp ? iTerm : (iTerm * vComp / nomV)) + uBiasUse;
                predictedRpm = predictRpm(rpm, distU, b0Use);

                // 5. Feedforward (12 V-normalized) + FSA Quad-PI (never voltage-divided unless legacy fullVoltageComp)
                double err = targetRpm - predictedRpm;
                double lo = cfg.allowNegativePower ? -1.0 : 0.0;
                double ff = cfg.kS * Math.signum(targetRpm) + cfg.kV * targetRpm + uBiasUse;
                if (cfg.ffVoltageComp && !cfg.fullVoltageComp) {
                    ff *= (nomV / vComp);
                }
                double gBoost = (repairOn && err > 0.0)
                        ? Math.min(1.65, Math.max(1.0, b0Nom / Math.max(200.0, b0Use))) : 1.0;
                double kpEff = (kpOvr >= 0.0 ? kpOvr : cfg.kP) * gBoost;
                double rawBase;
                if (cfg.bangBandRpm > 0.0 && err > cfg.bangBandRpm) {
                    rawBase = 1.0;
                } else if (cfg.bangBandRpm > 0.0 && err < -cfg.bangBandRpm) {
                    rawBase = lo;
                } else {
                    double qErr = cfg.qDeadzoneRpm > 0.0
                            ? (Math.abs(err) > cfg.qDeadzoneRpm ? Math.copySign(Math.abs(err) - cfg.qDeadzoneRpm, err) : 0.0)
                            : err;
                    double quad = cfg.kQ > 0.0 ? (cfg.kQ * gBoost) * qErr * Math.abs(qErr) : 0.0;
                    rawBase = ff + kpEff * err + quad + iTerm + dTerm;
                }
                double base = cfg.fullVoltageComp ? rawBase * nomV / vRaw : rawBase;
                double extra = cfg.fullVoltageComp ? extraPwr * nomV / vRaw : extraPwr;
                out = clip(base + extra, lo, 1.0);
                lastBoostApplied = out - clip(base, lo, 1.0);

                if (cfg.kI != 0.0 && Math.abs(measErr) < cfg.iZoneRpm
                        && !(out >= 1.0 && measErr > 0.0) && !(out <= lo && measErr < 0.0)) {
                    double lim = 0.10 / Math.abs(cfg.kI);
                    integ = clip(integ + measErr * dt, -lim, lim);
                }

                // 6. Push history with early-state future overlap ONLY in B1..B2 when deadTimeSec < tBall
                double uEff = out * vComp / nomV;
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

                // 7. Online (uBias + b0Hat) RecoveryFSA adaptation
                updateFaultRepairEstimator(delU, delP, lastNonBall, measErr, dt, b0Nom, singleNoiseFloor);
            }
        } else if (mode == Mode.OPEN_LOOP) {
            clearInactiveState();
            out = openLoopPower;
        } else {
            clearInactiveState();
            out = 0.0;
        }

        if (!Double.isFinite(out)) out = 0.0;
        power = out;
        return out;
    }

    private void clearInactiveState() {
        predictedRpm = rpm;
        integ = 0.0;
        recInteg = 0.0;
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
        ballInhibitSec = 0.0;
        ballSustainedSec = 0.0;
        faultTimerSec = 0.0;
        lastYDrop = 0.0;
        lastHmmDt = 0.0;
        lastDuRaw = 0.0;
        resetHmmBucket();
        resetAccelAndRlsWindows();
    }

    private double expandVelocity(int encPos, double hubVel, double nowSec) {
        // Fast path ONLY when the encoder cannot physically reach 16-bit signed wrap (32,768 ticks/s)
        double maxPossibleTicksPerSec = (cfg.maxRpm / Math.max(0.05, cfg.wheelPerEncoder))
                * Math.max(1.0, cfg.ticksPerRev) / 60.0;
        if (maxPossibleTicksPerSec < WRAP_SKIP_THRESH
                && Math.abs(hubVel) < WRAP_SKIP_THRESH && Math.abs(encPosVel) < WRAP_SKIP_THRESH) {
            encPosVel = hubVel;
            encPrevSec = Double.NaN;
            return hubVel;
        }
        double el = nowSec - encPrevSec;
        if (Double.isNaN(el) || el < 0.0 || el > 0.25) {
            encPrevPos = encPos;
            encPrevSec = nowSec;
            encPosVel = hubVel;
        } else if (el >= 0.050) {
            double rawPosVel = (encPos - encPrevPos) / el;
            if (Math.abs(rawPosVel - encPosVel) > 0.5 * VELOCITY_WRAP) {
                encPosVel = rawPosVel;
            } else {
                encPosVel = 0.70 * rawPosVel + 0.30 * encPosVel;
            }
            encPrevPos = encPos;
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
                                 boolean ballReady, boolean readyNow, double measErr, double uEffCmd,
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
        boolean activeBall = cfg.ballDetectionEnabled && targetRpm > 300.0 && ballReady;
        boolean pipeReady = sinceTargetChangeSec >= Math.max(0.08, cfg.deadTimeSec + 0.03);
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
        double pFEnt = (targetRpm > 100.0 && pipeReady) ? (1.0 - Math.exp(-0.50 * hmmDt)) : 0.0;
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
                    ? clip(targetRpm / cfg.ballDropCalibRpm, 0.5, 2.0) : 1.0;
            expDrop = cfg.expectedBallDropRpm * rpmScale;
        } else {
            expDrop = clip(0.024 * b0Eff, 45.0, 260.0);
        }
        double dBall = expDrop / tBall;
        double dBase = 0.75 * dFaultEst * pFaultRegime;
        hmmMean[0] = 0.0;
        hmmMean[1] = 0.78 * dBall + dBase;
        hmmMean[2] = 1.18 * dBall + dBase;
        hmmMean[3] = 1.05 * dBall + dBase;
        hmmMean[4] = 0.60 * dBall + dBase;
        hmmMean[5] = dBase;
        hmmMean[6] = dBase;
        hmmMean[7] = 0.75 * dFaultEst;
        hmmMean[8] = 0.75 * dFaultEst;
        hmmMean[9] = 0.75 * dFaultEst;
        double bVar = Math.pow(0.42 * dBall * hmmDt, 2);
        double fVar = Math.pow(Math.max(120.0, 0.06 * b0) * hmmDt, 2);
        hmmVar[0] = 0.0;
        hmmVar[1] = bVar;
        hmmVar[2] = bVar;
        hmmVar[3] = bVar;
        hmmVar[4] = bVar;
        hmmVar[5] = fVar;
        hmmVar[6] = fVar;
        hmmVar[7] = fVar;
        hmmVar[8] = fVar;
        hmmVar[9] = fVar;

        double maxLog = -1e18;
        for (int j = 0; j < 10; j++) {
            double vj = sObs + hmmVar[j];
            double er = yDrop - hmmMean[j] * hmmDt;
            double z2 = Math.min(16.0, (er * er) / vj);
            hmmLog[j] = -0.5 * Math.log(vj) - 0.5 * z2 + Math.log(Math.max(1e-15, hmmPred[j]));
            if (hmmLog[j] > maxLog) maxLog = hmmLog[j];
        }
        double tot = 0.0;
        for (int j = 0; j < 10; j++) {
            hmm[j] = Math.exp(hmmLog[j] - maxLog);
            tot += hmm[j];
        }
        double invTot = 1.0 / Math.max(1e-15, tot);
        for (int j = 0; j < 10; j++) hmm[j] *= invTot;

        pBall = activeBall ? (hmm[1] + hmm[2] + hmm[3] + hmm[4]) : 0.0;
        double pRec = hmm[5] + hmm[6];
        double pFaultRaw = hmm[9] + 0.35 * hmm[8];

        // A real FTC ball never stays in contact > 3.5*tBall (~280-300 ms); sustained ball-sized
        // drag beyond that threshold is a severe fault (belt slip / dead motor), not a ball.
        boolean reclassifiedFault = false;
        if (pBall > 0.25) ballSustainedSec += hmmDt;
        else if (pBall < 0.15) ballSustainedSec = 0.0;
        if (activeBall && ballSustainedSec > Math.max(0.30, 3.5 * tBall)) {
            double bMass = hmm[1] + hmm[2] + hmm[3] + hmm[4];
            hmm[1] = 0.0;
            hmm[2] = 0.0;
            hmm[3] = 0.0;
            hmm[4] = 0.0;
            hmm[9] += bMass;
            pBall = 0.0;
            ballCooldown = 0.0;
            ballSustainedSec = 0.0;
            double dFaultNomTmp = Math.max(180.0, 0.09 * b0);
            double dObsTmp = clip((yDrop / Math.max(hmmDt, 0.010)) / 0.75, dFaultNomTmp, 0.85 * b0);
            dFaultEst = Math.max(dFaultEst, dObsTmp);
            pFaultRegime = Math.max(pFaultRegime, 0.75);
            pFaultRaw = Math.max(pFaultRaw, hmm[9]);
            if (!feeding) ballInhibitSec = 0.0;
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
            if (ballArmed && pBall > 0.85) {
                ballArmed = false;
                justShot = true;
                shotCount++;
            } else if (!ballArmed && pBall < 0.25) {
                ballArmed = true;
            }
        } else {
            ballArmed = true;
        }

        // Refresh ball/feed fault-inhibit timer whenever feeding, ball impact detected, or shot just fired
        if (feeding || pBall > 0.50 || justShot) {
            ballInhibitSec = BALL_INHIBIT_SEC;
        }

        // Decoupled fault regime & 1.0 s confirmation timer:
        // inhibited while feeding or right after a ball; active during both cold spin-up and steady hold
        // whenever RPM fails to reach target AND actual acceleration/response lags the nominal plant model.
        boolean nonBall = (pBall < 0.10) && (ballCooldown <= 0.0) && (pRec < 0.35);
        boolean noActiveBall = (pBall < 0.50) && (ballCooldown <= 0.0);
        lastNonBall = nonBall;
        boolean faultInhibited = feeding || (ballInhibitSec > 0.0);
        double dFaultNom = Math.max(180.0, 0.09 * b0);
        if (targetRpm > 100.0 && pipeReady && noActiveBall && !faultInhibited) {
            pFaultRegime += (1.0 - Math.exp(-hmmDt / 0.12)) * (pFaultRaw - pFaultRegime);
            if (pFaultRaw > 0.25) {
                double dObs = clip((yDrop / Math.max(hmmDt, 0.010)) / 0.75, 0.5 * dFaultNom, 0.85 * b0);
                dFaultEst += (1.0 - Math.exp(-hmmDt / 0.25)) * (dObs - dFaultEst);
            } else {
                dFaultEst += (1.0 - Math.exp(-hmmDt / 0.60)) * (dFaultNom - dFaultEst);
            }
            double deficitThresh = Math.max(cfg.readyToleranceRpm, Math.max(0.03 * targetRpm, 2.8 * singleNoiseFloor));
            boolean modelAccelLag = (aNom > Math.max(200.0, 0.06 * b0))
                    && ((aNom - aFiltEst) > Math.max(200.0, Math.max(0.08 * b0, 0.35 * aNom)));
            boolean steadyDeficit = (measErr > deficitThresh) && (aFiltEst < 0.15 * b0)
                    && (uEffCmd > cfg.kS + cfg.kV * targetRpm + 0.05);
            boolean failingToReach = !readyNow && (measErr > cfg.readyToleranceRpm);
            if (failingToReach && (pFaultRegime >= 0.50 || modelAccelLag || steadyDeficit)) {
                faultTimerSec = Math.min(cfg.faultConfirmSec + 1.0, faultTimerSec + hmmDt);
            } else if (readyNow || (pFaultRegime < 0.25 && Math.abs(measErr) <= cfg.readyToleranceRpm)) {
                faultTimerSec = 0.0;
            } else {
                faultTimerSec = Math.max(0.0, faultTimerSec - 2.0 * hmmDt);
            }
            if (faultTimerSec >= cfg.faultConfirmSec) faultConfirmed = true;
        } else {
            if (faultInhibited || readyNow || targetRpm <= 100.0) {
                faultTimerSec = 0.0;
            }
            if (targetRpm <= 100.0 || faultInhibited) {
                pFaultRegime *= Math.exp(-hmmDt / 0.30);
            }
        }
        pFault = Math.max(hmm[9], pFaultRegime);

        // Online calm noise tracker (maintained in single-sample variance units)
        if (nonBall && pFault < 0.25 && Math.abs(yDrop) < 6.0 * singleNoiseFloor) {
            double obsVarExcess = yDrop * yDrop - Math.max(0.0, sObs - rObsUse);
            double estSingleR = clip(obsVarExcess * nUse, singleFloorVar, 16.0 * singleFloorVar);
            rEstVar += (1.0 - Math.exp(-hmmDt / 0.50)) * (estSingleR - rEstVar);
        }

        lastYDrop = yDrop;
        lastHmmDt = hmmDt;
    }

    private void updateFaultRepairEstimator(double uDel, double pDel, boolean nonBall,
                                            double measErr, double dt, double b0Nom, double noiseFloor) {
        boolean repairOn = isFaultRepairActive();
        double kvScale = clip(cfg.kV / KV_REF, 0.25, 2.5);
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
                rlsStartRaw = rawRpm;
                rlsStartFilt = rpm;
                rlsAccDt = 0.0;
                rlsAccU = 0.0;
                rlsMinP = 1.0;
                rlsAllNonBall = true;
                rlsWinInit = true;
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
                            b0Hat = clip(b0Hat + kRls * (aObs - b0Hat * du), 0.45 * b0Nom, 1.03 * b0Nom);
                            pB0 = clip((1.0 - kRls * du) * pPred, 100.0 * 100.0, Math.pow(0.55 * b0Nom, 2));
                        }
                    }
                    rlsStartRaw = rawRpm;
                    rlsStartFilt = rpm;
                    rlsAccDt = 0.0;
                    rlsAccU = 0.0;
                    rlsMinP = 1.0;
                    rlsAllNonBall = true;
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

    private static double clip(double v, double lo, double hi) {
        if (!Double.isFinite(v)) return (lo <= 0.0 && hi >= 0.0) ? 0.0 : lo;
        if (v < lo) return lo;
        if (v > hi) return hi;
        return v;
    }

    // ---- Telemetry & state getters
    public Mode mode() { return mode; }
    public double rpm() { return rpm; }
    public double rawRpm() { return rawRpm; }
    public double predictedRpm() { return predictedRpm; }
    public double targetRpm() { return mode == Mode.VELOCITY ? targetRpm : 0.0; }
    public double errorRpm() { return targetRpm() - rpm; }
    public double power() { return power; }
    public double lastBoostApplied() { return lastBoostApplied; }
    public double integral() { return integ; }
    public double batteryVoltage() { return batteryV; }
    public int ticks() { return ticks; }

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
}
