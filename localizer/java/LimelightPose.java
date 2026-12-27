package org.firstinspires.ftc.teamcode.localizers;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;
import java.util.Locale;

/**
 * Standalone BIOBUZZ Limelight 3A field-pose observer, AdaptiveEkf frame extractor, and
 * operator-gated manual-reset helper (zero team-specific dependencies).
 *
 * Math & gating:
 *   - Flat-HIVE un-rotation (floor constraint z = 0 around Y-axis pivot at h = 1.1163224 m)
 *     + 150 ms stable HIVE tilt gate + mid-tilt |theta| <= 23 deg rejection.
 *   - M3g (gyro-locked fixed +/-30 deg mechanical-stop XY via getTargetPoseRobotSpace() + heading)
 *     for both 2+tag and unambiguous 1-tag (-tgt_rs_y >= 1.18 m UP or <= 0.98 m DOWN) updates.
 *   - M3a (fixed +/-30 deg MT1) for 2+tag heading + large-heading-error / CUSUM recovery.
 *   - 4-factor adaptive R metadata (tag count, camera-to-tag distance, normalized image edge/corner
 *     fraction, and pipeline/capture/stale latency) populated into a reusable zero-allocation EkfFrame.
 *
 * Safety contract:
 *   - Camera-to-robot mount offset is configured ONLY in the Limelight Web UI (never added in Java).
 *   - update() never writes directly to odometry; pass lastEkfFrame() into EkfLocalizer.feedVision()
 *     or call snapPose() explicitly on an operator-triggered manual reset.
 */
public class LimelightPose {
    public enum Alliance { RED, BLUE }
    public enum Mode { OFF, WATCH }

    /** Enable/disable Limelight polling at INIT. */
    public static Mode mode = Mode.WATCH;
    /** FTC-to-Pedro coordinate rotation (deg; -90 deg for standard flat-HIVE .fmap). */
    public static double ftcRotDeg = -90.0;

    /** Standard FTC 12 ft x 12 ft Pedro field geometry (inches). */
    public static double fieldCenterIn = 72.0;
    public static double wallMinIn = 1.5;
    public static double wallMaxIn = 142.5;

    // ---- HIVE MT1 gating parameters
    public static int minTags = 2;
    public static double minHiveTiltDeg = 23.0;
    public static double hiveStableMs = 150.0;
    public static double maxTiltChangeDeg = 2.0;

    // ---- Passive anomaly warning & manual reset parameters
    public static double anomalyWarnIn = 4.0;
    public static double anomalyWarnDeg = 5.0;
    public static double anomalyHoldSec = 0.40;
    public static double manualHoldSec = 0.35;
    public static double headingResetMinDeg = 5.0;
    public static double stillSpeedInS = 1.5;
    public static double stillTurnDegS = 3.0;
    public static double maxSpreadIn = 2.5;
    public static double maxHeadingSpreadDeg = 5.0;
    public static int defaultPipeline = 0;

    /** HardwareMap name of the Limelight 3A (Control Hub USB 3.0 Ethernet device). */
    public static final String DEVICE = "limelight";
    public static final int PIPELINE_RED = 0;
    public static final int PIPELINE_BLUE = 1;

    static final double M_TO_IN = 39.37007874015748;
    // BIOBUZZ HIVE pivot height: 43.9497007874 in = 1.1163224 m
    static final double HIVE_PIVOT_HEIGHT_M = 43.9497007874 * 0.0254;
    // Official BIOBUZZ HIVE mechanical-stop tilt (+/-30 deg) and flat-HIVE tag coordinates (m, FTC frame)
    static final double HIVE_FIXED_TILT_DEG = 30.0;
    static final double HIVE_TAG_ABS_X_M = 0.36243411;
    static final double HIVE_TAG_Z_M = 1.07826892;
    private static final double[] HIVE_TAG_FLAT_X_M = {
        -HIVE_TAG_ABS_X_M, -HIVE_TAG_ABS_X_M, -HIVE_TAG_ABS_X_M, -HIVE_TAG_ABS_X_M, // 30..33 RED B
        +HIVE_TAG_ABS_X_M, +HIVE_TAG_ABS_X_M, +HIVE_TAG_ABS_X_M, +HIVE_TAG_ABS_X_M, // 34..37 RED A
        +HIVE_TAG_ABS_X_M, +HIVE_TAG_ABS_X_M, +HIVE_TAG_ABS_X_M, +HIVE_TAG_ABS_X_M, // 38..41 BLUE A
        -HIVE_TAG_ABS_X_M, -HIVE_TAG_ABS_X_M, -HIVE_TAG_ABS_X_M, -HIVE_TAG_ABS_X_M  // 42..45 BLUE B
    };
    private static final double[] HIVE_TAG_FLAT_Y_M = {
        -0.15875, -0.25400, -0.39370, -0.48895, // 30..33 RED B
        -0.48895, -0.39370, -0.25400, -0.15875, // 34..37 RED A
        +0.15875, +0.25400, +0.39370, +0.48895, // 38..41 BLUE A
        +0.48895, +0.39370, +0.25400, +0.15875  // 42..45 BLUE B
    };
    static final double MAX_HIVE_TILT_DEG = 35.0;
    static final double TILT_TOL_DEG = 0.01;
    static final double MAX_LEVEL_ERR_DEG = 10.0;
    static final double MAX_STALE_MS = 100.0;
    static final double FIELD_MARGIN_IN = 6.0;
    static final long MAX_HIVE_GAP_NS = 200_000_000L;
    static final long ANOMALY_DROPOUT_GRACE_NS = 400_000_000L;
    static final long MANUAL_DROPOUT_NS = 350_000_000L;
    static final int MANUAL_MIN_FRAMES = 3;
    static final int POSE_BUF_CAP = 128;
    static final double MAX_LATENCY_COMP_MS = 250.0;
    static final long MAX_INTERP_GAP_NS = 250_000_000L;
    // Limelight 3A half-FOV (degrees) for normalized image edge/corner fraction in AdaptiveEkf R scaling
    static final double LL3A_HALF_HFOV_DEG = 31.65;
    static final double LL3A_HALF_VFOV_DEG = 24.85;
    // Tightened 1-tag -tgt_rs_y height-above-floor thresholds (m) for unambiguous UP vs DOWN HIVE tilt sign
    static final double ONE_TAG_UP_MIN_Z_M = 1.18;
    static final double ONE_TAG_DOWN_MAX_Z_M = 0.98;

    private final Limelight3A ll;
    private final Mode modeHere;
    private final boolean desk;
    private Alliance alliance;
    private String status;

    private boolean hasLastFrameTs = false;
    private double lastFrameTs = Double.NaN;
    private long lastHubTs = Long.MIN_VALUE;

    private int tags = 0;
    private double llX = Double.NaN, llY = Double.NaN, llHeadingDeg = Double.NaN;
    private double errIn = Double.NaN, suggestRot = Double.NaN;
    private double lastHiveTiltDeg = Double.NaN, lastLevelErrDeg = Double.NaN;
    private int resets = 0;
    private String lastResetKind = "-";
    private double lastResetErrIn = Double.NaN;

    private boolean hiveTiltValid = false;
    private long hiveStableSinceNs = 0L;
    private long lastHiveSampleNs = 0L;
    private double hiveStableRefDeg = Double.NaN;
    private boolean hiveStable = false;

    private boolean anomalyActive = false;
    private String anomalyReason = "";
    private double anomalyErrIn = Double.NaN;
    private double anomalyHdgErrDeg = Double.NaN;
    private long anomalySinceNs = 0L;
    private long anomalyLastSeenNs = 0L;
    private int anomalyBadFrames = 0;

    private boolean manActive = false;
    private boolean manReady = false;
    private long manStartNs = 0L;
    private long manLastGoodNs = 0L;
    private int manCount = 0;
    private int manM3gCount = 0;
    private boolean manAnchorIsM3g = false;
    private double manAnchorX = 0.0, manAnchorY = 0.0, manAnchorHdgRad = 0.0;
    private double manSumX = 0.0, manSumY = 0.0;
    private double manSumFullX = 0.0, manSumFullY = 0.0, manSumSinH = 0.0, manSumCosH = 0.0;
    private String manBlockReason = "no tags";

    /**
     * Reusable zero-allocation vision observation extracted on every fresh valid Limelight frame
     * for AdaptiveEkf (2+tag UP/DOWN via M3a/M3g; 1-tag via -tgt_rs_y M3g).
     */
    public static final class EkfFrame {
        public boolean valid;
        public int nTags;
        public int m3gTagCount;
        public double staleMs;
        public double captureMs;
        public double targetingMs;
        public double avgDistM;
        public double maxEdgeFrac;
        public double hiveTiltDeg;
        public double levelErrDeg;
        public int tiltSign;
        public boolean hasM3a;
        public double m3aXIn;
        public double m3aYIn;
        public double m3aHdgRad;
        public boolean hasM3gBasis;
        public double tagFtcX;
        public double tagFtcY;
        public double meanFwdM;
        public double meanLeftM;
        public double ftcRotDeg;
        public double fieldCenterIn;
        public double wallMinIn;
        public double wallMaxIn;

        void clear() {
            valid = false;
            nTags = 0;
            m3gTagCount = 0;
            staleMs = Double.NaN;
            captureMs = 0.0;
            targetingMs = 0.0;
            avgDistM = Double.NaN;
            maxEdgeFrac = Double.NaN;
            hiveTiltDeg = Double.NaN;
            levelErrDeg = Double.NaN;
            tiltSign = 0;
            hasM3a = false;
            m3aXIn = Double.NaN;
            m3aYIn = Double.NaN;
            m3aHdgRad = Double.NaN;
            hasM3gBasis = false;
            tagFtcX = Double.NaN;
            tagFtcY = Double.NaN;
            meanFwdM = Double.NaN;
            meanLeftM = Double.NaN;
        }
    }

    private LLResult lastRawResult = null;
    private boolean lastFrameGoodObs = false;
    private boolean lastObsUsedM3g = false;
    private final EkfFrame ekfFrame = new EkfFrame();
    private double lastRawAvgDistM = Double.NaN;

    private final long[] bufNs = new long[POSE_BUF_CAP];
    private final double[] bufX = new double[POSE_BUF_CAP];
    private final double[] bufY = new double[POSE_BUF_CAP];
    private final double[] bufHdg = new double[POSE_BUF_CAP];
    private int bufHead = 0;
    private int bufSize = 0;
    private double interpX = Double.NaN, interpY = Double.NaN, interpHdg = Double.NaN;

    private long lastNowNs = 0L;
    private double lastOdoX = Double.NaN, lastOdoY = Double.NaN, lastHeadingRad = Double.NaN;
    private boolean lastPoseLost = false;

    public LimelightPose(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    public LimelightPose(HardwareMap hardwareMap, Alliance alliance) {
        this.modeHere = mode;
        this.desk = false;
        this.alliance = alliance;
        Limelight3A dev = null;
        if (modeHere != Mode.OFF && hardwareMap != null) {
            try {
                dev = hardwareMap.tryGet(Limelight3A.class, DEVICE);
            } catch (RuntimeException e) {
                dev = null;
            }
            if (dev == null) {
                try {
                    List<Limelight3A> all = hardwareMap.getAll(Limelight3A.class);
                    if (all != null && !all.isEmpty()) dev = all.get(0);
                } catch (RuntimeException e) {
                    dev = null;
                }
            }
        }
        this.ll = dev;
        if (ll != null) {
            ll.setPollRateHz(100);
            int pipe = expectedPipeline();
            if (pipe >= 0) ll.pipelineSwitch(pipe);
            ll.start();
            status = pipe >= 0 ? ("started, pipeline " + pipe) : "started (active pipeline)";
        } else {
            status = modeHere == Mode.OFF ? "off" : "no '" + DEVICE + "' in hardware config";
            manBlockReason = "LL off";
        }
    }

    /** Desk-test constructor (no hardware; drives pure stepFrame() logic with virtual clock). */
    public LimelightPose(Mode modeForDesk, Alliance allianceForDesk) {
        this.modeHere = modeForDesk;
        this.desk = true;
        this.alliance = allianceForDesk;
        this.ll = null;
        this.status = "desk " + modeForDesk;
        if (modeForDesk == Mode.OFF) manBlockReason = "LL off";
    }

    /** Sets active alliance and switches Limelight pipeline (RED -> 0, BLUE -> 1). */
    public void setAlliance(Alliance alliance) {
        if (alliance == null || alliance == this.alliance) return;
        this.alliance = alliance;
        int pipe = expectedPipeline();
        if (ll != null && pipe >= 0) {
            try {
                ll.pipelineSwitch(pipe);
            } catch (RuntimeException ignored) {
            }
        }
        resetHiveStability();
        resetManualWindow("no tags");
    }

    public Alliance alliance() { return alliance; }

    public int expectedPipeline() {
        if (alliance == Alliance.RED) return PIPELINE_RED;
        if (alliance == Alliance.BLUE) return PIPELINE_BLUE;
        return defaultPipeline;
    }

    /** Stops Limelight polling cleanly (call from OpMode.stop()). */
    public void stop() {
        if (ll != null) {
            try {
                ll.stop();
            } catch (RuntimeException ignored) {
            }
        }
    }

    public boolean active() { return ll != null; }
    public Mode mode() { return modeHere; }

    /**
     * Polls Limelight once per loop after localizer.update().
     * Populates lastEkfFrame() for EkfLocalizer.feedVision() and updates anomaly/manual-reset state.
     */
    public void update(double x, double y, double headingRad, double speedInS, double turnDegS,
                       boolean poseLost, long nowNs) {
        if (ll == null) return;
        LLResult r = ll.getLatestResult();
        lastRawResult = r;
        boolean valid = r != null && r.isValid();
        int actualPipe = r == null ? -1 : r.getPipelineIndex();
        int botposeTags = r == null ? 0 : r.getBotposeTagCount();
        double staleMs = r == null ? 1e9 : r.getStaleness();
        double capLatencyMs = r == null ? 0.0 : r.getCaptureLatency();
        double tgtLatencyMs = r == null ? 0.0 : r.getTargetingLatency();
        lastRawAvgDistM = (valid && r != null) ? r.getBotposeAvgDist() : Double.NaN;
        double frameTs = r == null ? Double.NaN : r.getTimestamp();
        long hubTs = r == null ? Long.MIN_VALUE : r.getControlHubTimeStamp();

        boolean isNewFrame = false;
        if (valid) {
            if (Double.isFinite(frameTs)) {
                isNewFrame = !hasLastFrameTs || Double.compare(frameTs, lastFrameTs) != 0;
                if (isNewFrame) {
                    lastFrameTs = frameTs;
                    hasLastFrameTs = true;
                    lastHubTs = hubTs;
                }
            } else if (hubTs != lastHubTs) {
                isNewFrame = true;
                lastHubTs = hubTs;
            }
        }

        int expPipe = expectedPipeline();
        if (valid && alliance != null && actualPipe >= 0 && expPipe >= 0 && actualPipe != expPipe) {
            valid = false;
            isNewFrame = false;
            botposeTags = 0;
        }

        Pose3D mt1 = valid ? r.getBotpose() : null;
        boolean hasMt1 = isPopulated(mt1);
        double mt1X = hasMt1 ? mt1.getPosition().x : Double.NaN;
        double mt1Y = hasMt1 ? mt1.getPosition().y : Double.NaN;
        double mt1Z = hasMt1 ? mt1.getPosition().z : Double.NaN;
        double mt1Roll = hasMt1 ? mt1.getOrientation().getRoll(AngleUnit.DEGREES) : Double.NaN;
        double mt1Pitch = hasMt1 ? mt1.getOrientation().getPitch(AngleUnit.DEGREES) : Double.NaN;
        double mt1Yaw = hasMt1 ? mt1.getOrientation().getYaw(AngleUnit.DEGREES) : Double.NaN;

        int[] tagIds = null;
        double[] tagRsX = null;
        double[] tagRsY = null;
        double[] tagRsZ = null;
        double[] tagCsDistM = null;
        double[] tagEdgeFrac = null;
        if (valid && r != null) {
            List<LLResultTypes.FiducialResult> raw = r.getFiducialResults();
            if (raw == null || raw.isEmpty()) {
                tagIds = new int[0];
            } else {
                int n = raw.size();
                tagIds = new int[n];
                tagRsX = new double[n];
                tagRsY = new double[n];
                tagRsZ = new double[n];
                tagCsDistM = new double[n];
                tagEdgeFrac = new double[n];
                for (int i = 0; i < n; i++) {
                    LLResultTypes.FiducialResult f = raw.get(i);
                    tagIds[i] = f != null ? f.getFiducialId() : -1;
                    Pose3D rs = f != null ? f.getTargetPoseRobotSpace() : null;
                    Position pos = rs != null ? rs.getPosition() : null;
                    if (pos != null && Double.isFinite(pos.x) && Double.isFinite(pos.y) && Double.isFinite(pos.z)
                            && !(pos.x == 0.0 && pos.y == 0.0 && pos.z == 0.0)) {
                        tagRsX[i] = pos.x;
                        tagRsY[i] = pos.y;
                        tagRsZ[i] = pos.z;
                    } else {
                        tagRsX[i] = Double.NaN;
                        tagRsY[i] = Double.NaN;
                        tagRsZ[i] = Double.NaN;
                    }
                    Pose3D cs = f != null ? f.getTargetPoseCameraSpace() : null;
                    Position csPos = cs != null ? cs.getPosition() : null;
                    if (csPos != null && Double.isFinite(csPos.x) && Double.isFinite(csPos.y) && Double.isFinite(csPos.z)
                            && !(csPos.x == 0.0 && csPos.y == 0.0 && csPos.z == 0.0)) {
                        tagCsDistM[i] = Math.sqrt(csPos.x * csPos.x + csPos.y * csPos.y + csPos.z * csPos.z);
                    } else {
                        tagCsDistM[i] = Double.NaN;
                    }
                    if (f != null) {
                        double tx = f.getTargetXDegrees();
                        double ty = f.getTargetYDegrees();
                        if (Double.isFinite(tx) && Double.isFinite(ty)) {
                            tagEdgeFrac[i] = Math.max(0.0, Math.hypot(tx / LL3A_HALF_HFOV_DEG, ty / LL3A_HALF_VFOV_DEG));
                        } else {
                            tagEdgeFrac[i] = Double.NaN;
                        }
                    } else {
                        tagEdgeFrac[i] = Double.NaN;
                    }
                }
            }
        }
        stepFrame(nowNs, isNewFrame, valid, botposeTags, staleMs,
                tagIds, tagRsX, tagRsY, tagRsZ, tagCsDistM, tagEdgeFrac,
                hasMt1, mt1X, mt1Y, mt1Z, mt1Roll, mt1Pitch, mt1Yaw,
                x, y, headingRad, speedInS, turnDegS, poseLost,
                fieldCenterIn, wallMinIn, wallMaxIn, capLatencyMs, tgtLatencyMs);
    }

    /** Deterministic single-step pipeline (called by update() and offline tests). */
    public void stepFrame(long nowNs, boolean isNewFrame, boolean valid, int botposeTagCount, double staleMs,
                          int[] tagIds, double[] tagRsX, double[] tagRsY, double[] tagRsZ,
                          double[] tagCsDistM, double[] tagEdgeFrac,
                          boolean hasMt1, double mt1XM, double mt1YM, double mt1ZM,
                          double mt1RollDeg, double mt1PitchDeg, double mt1YawDeg,
                          double x, double y, double heading, double speedInS, double turnDegS,
                          boolean poseLost, double center, double wallMin, double wallMax,
                          double captureLatencyMs, double targetingLatencyMs) {
        lastNowNs = nowNs;
        lastOdoX = x;
        lastOdoY = y;
        lastHeadingRad = heading;
        lastPoseLost = poseLost;
        ekfFrame.clear();

        if (poseLost || !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
            clearPoseHistory();
        } else {
            recordPoseHistory(nowNs, x, y, heading);
        }

        int idCount = tagIds == null ? 0 : tagIds.length;
        tags = valid ? Math.max(Math.max(0, botposeTagCount), idCount) : 0;
        if (modeHere == Mode.OFF) {
            manReady = false;
            manBlockReason = "LL off";
            return;
        }

        double cl = Double.isFinite(captureLatencyMs) ? Math.max(0.0, captureLatencyMs) : 0.0;
        double tl = Double.isFinite(targetingLatencyMs) ? Math.max(0.0, targetingLatencyMs) : 0.0;
        double st = Double.isFinite(staleMs) ? Math.max(0.0, staleMs) : 0.0;
        double latMs = Math.max(0.0, Math.min(MAX_LATENCY_COMP_MS, cl + tl + st));

        double refX = x, refY = y, refHdg = heading;
        if (!poseLost) {
            long capNs = nowNs - Math.round(latMs * 1e6);
            lookupPoseAt(capNs, x, y, heading);
            refX = interpX;
            refY = interpY;
            refHdg = interpHdg;
        }

        boolean freshValid = valid && staleMs <= MAX_STALE_MS;
        boolean hasGoodObs = false;
        boolean hasM3g = false;
        double obsX = Double.NaN, obsY = Double.NaN;
        double fullX = Double.NaN, fullY = Double.NaN, fullHdgRad = Double.NaN;
        String frameBlockReason = null;

        if (freshValid && isNewFrame) {
            boolean allowed = tagsAllowedForHive(tagIds, alliance);
            boolean hasTagIds = tagIds != null && tagIds.length > 0;
            int reqTags = Math.max(1, minTags);

            double[] sol = (hasMt1 && allowed && (botposeTagCount >= reqTags || (botposeTagCount >= 2 && idCount >= 2)))
                    ? solveHiveFlatPose(mt1XM, mt1YM, mt1ZM, mt1RollDeg, mt1PitchDeg, mt1YawDeg)
                    : null;
            int sharedTiltSign = (sol != null && Math.abs(sol[3]) > minHiveTiltDeg)
                    ? (sol[3] > 0.0 ? 1 : -1) : 0;
            double[] m3a = (sharedTiltSign != 0)
                    ? solveFixedTiltMt1(mt1XM, mt1YM, mt1ZM, mt1RollDeg, mt1PitchDeg, mt1YawDeg, sharedTiltSign)
                    : null;
            double[] m3aPedro = m3a != null ? toOurs(m3a[0], m3a[1], ftcRotDeg, center) : null;
            double m3aHdgDeg = m3a != null ? ourHeadingDeg(m3a[2], ftcRotDeg) : Double.NaN;

            populateEkfFrame(botposeTagCount, staleMs, cl, tl,
                    tagIds, tagRsX, tagRsY, tagRsZ, tagCsDistM, tagEdgeFrac,
                    allowed, hasTagIds, sol, m3aPedro, m3aHdgDeg,
                    center, wallMin, wallMax);

            if (tags == 0) {
                frameBlockReason = "no tags";
            } else if (!allowed) {
                resetHiveStability();
                frameBlockReason = "mixed tags";
            } else if (botposeTagCount < reqTags) {
                frameBlockReason = reqTags + " tags needed";
            } else if (!hasMt1) {
                resetHiveStability();
                frameBlockReason = "tilt/flip";
            } else if (sol == null) {
                lastHiveTiltDeg = Double.NaN;
                lastLevelErrDeg = Double.NaN;
                resetHiveStability();
                frameBlockReason = "tilt/flip";
            } else {
                double hiveAngleDeg = sol[3];
                lastHiveTiltDeg = hiveAngleDeg;
                lastLevelErrDeg = sol[4];
                if (Math.abs(hiveAngleDeg) <= minHiveTiltDeg) {
                    resetHiveStability();
                    frameBlockReason = "hive moving";
                } else if (!hasUpHiveTag(tagIds, alliance, hiveAngleDeg)) {
                    frameBlockReason = "lower cell";
                } else if (!updateHiveStability(hiveAngleDeg, nowNs)) {
                    frameBlockReason = "hive unstable";
                } else if (m3a == null || m3aPedro == null) {
                    frameBlockReason = "tilt/flip";
                } else {
                    fullX = m3aPedro[0];
                    fullY = m3aPedro[1];
                    fullHdgRad = Math.toRadians(m3aHdgDeg);
                    if (!poseLost && Double.isFinite(heading)) {
                        suggestRot = suggestRotDeg(Math.toDegrees(heading), m3a[2]);
                    }
                    if (Double.isFinite(fullX) && Double.isFinite(fullY) && Double.isFinite(fullHdgRad)) {
                        double[] m3gP = null;
                        if (!poseLost && Double.isFinite(refHdg)) {
                            if (ekfFrame.valid && ekfFrame.hasM3gBasis
                                    && ekfFrame.m3gTagCount >= reqTags && ekfFrame.tiltSign == sharedTiltSign) {
                                double ftcYawRad = refHdg - Math.toRadians(ftcRotDeg);
                                double cy = Math.cos(ftcYawRad), sy = Math.sin(ftcYawRad);
                                double robFtcX = ekfFrame.tagFtcX - (cy * ekfFrame.meanFwdM - sy * ekfFrame.meanLeftM);
                                double robFtcY = ekfFrame.tagFtcY - (sy * ekfFrame.meanFwdM + cy * ekfFrame.meanLeftM);
                                if (Double.isFinite(robFtcX) && Double.isFinite(robFtcY)) {
                                    m3gP = toOurs(robFtcX, robFtcY, ftcRotDeg, center);
                                }
                            } else {
                                m3gP = solveGyroFixedXY(tagIds, tagRsX, tagRsY, tagRsZ,
                                        sharedTiltSign, refHdg, ftcRotDeg, center, reqTags);
                            }
                        }
                        boolean fullOn = onField(fullX, fullY, wallMin, wallMax);
                        if (m3gP != null && Double.isFinite(m3gP[0]) && Double.isFinite(m3gP[1])) {
                            boolean m3gOn = onField(m3gP[0], m3gP[1], wallMin, wallMax);
                            if (m3gOn) {
                                hasM3g = true;
                                obsX = m3gP[0];
                                obsY = m3gP[1];
                                hasGoodObs = true;
                            } else if (fullOn && angleDiffDeg(fullHdgRad, refHdg) >= headingResetMinDeg) {
                                obsX = fullX;
                                obsY = fullY;
                                hasGoodObs = true;
                            } else {
                                obsX = m3gP[0];
                                obsY = m3gP[1];
                                frameBlockReason = "off field";
                            }
                        } else {
                            obsX = fullX;
                            obsY = fullY;
                            if (fullOn) {
                                hasGoodObs = true;
                            } else {
                                frameBlockReason = "off field";
                            }
                        }
                        llX = obsX;
                        llY = obsY;
                        llHeadingDeg = m3aHdgDeg;
                        lastObsUsedM3g = hasM3g;
                        double cmpX = (!poseLost && Double.isFinite(refX)) ? refX : x;
                        double cmpY = (!poseLost && Double.isFinite(refY)) ? refY : y;
                        errIn = (Double.isFinite(cmpX) && Double.isFinite(cmpY))
                                ? Math.hypot(obsX - cmpX, obsY - cmpY) : Double.NaN;
                    } else {
                        frameBlockReason = "tilt/flip";
                    }
                }
            }
        }

        if (!freshValid) {
            lastFrameGoodObs = false;
            lastObsUsedM3g = false;
        } else if (isNewFrame) {
            lastFrameGoodObs = hasGoodObs;
            if (!hasGoodObs) lastObsUsedM3g = false;
        }

        updateAnomaly(nowNs, isNewFrame && hasGoodObs, obsX, obsY, fullHdgRad, refX, refY, refHdg, poseLost);
        updateManualWindow(nowNs, isNewFrame, freshValid, hasGoodObs, hasM3g, obsX, obsY, fullX, fullY, fullHdgRad,
                frameBlockReason, speedInS, turnDegS, poseLost);
    }

    private void clearPoseHistory() {
        bufHead = 0;
        bufSize = 0;
    }

    private void recordPoseHistory(long nowNs, double x, double y, double hdgRad) {
        if (bufSize > 0) {
            int last = (bufHead - 1 + POSE_BUF_CAP) % POSE_BUF_CAP;
            if (nowNs < bufNs[last]) {
                clearPoseHistory();
            } else if (nowNs == bufNs[last]) {
                bufX[last] = x;
                bufY[last] = y;
                bufHdg[last] = hdgRad;
                return;
            }
        }
        bufNs[bufHead] = nowNs;
        bufX[bufHead] = x;
        bufY[bufHead] = y;
        bufHdg[bufHead] = hdgRad;
        bufHead = (bufHead + 1) % POSE_BUF_CAP;
        if (bufSize < POSE_BUF_CAP) bufSize++;
    }

    private void lookupPoseAt(long capNs, double fallbackX, double fallbackY, double fallbackHdg) {
        interpX = fallbackX;
        interpY = fallbackY;
        interpHdg = fallbackHdg;
        if (bufSize < 2) return;
        int oldest = (bufHead - bufSize + POSE_BUF_CAP) % POSE_BUF_CAP;
        int newest = (bufHead - 1 + POSE_BUF_CAP) % POSE_BUF_CAP;
        if (capNs < bufNs[oldest] || capNs > bufNs[newest]) return;

        int hi = newest;
        for (int step = 1; step < bufSize; step++) {
            int lo = (newest - step + POSE_BUF_CAP) % POSE_BUF_CAP;
            if (bufNs[lo] <= capNs) {
                long t0 = bufNs[lo];
                long t1 = bufNs[hi];
                long dt = t1 - t0;
                if (dt <= 0L || dt > MAX_INTERP_GAP_NS) return;
                double a = (double) (capNs - t0) / (double) dt;
                interpX = bufX[lo] + a * (bufX[hi] - bufX[lo]);
                interpY = bufY[lo] + a * (bufY[hi] - bufY[lo]);
                double dh = Math.toRadians(wrap180(Math.toDegrees(bufHdg[hi] - bufHdg[lo])));
                interpHdg = bufHdg[lo] + a * dh;
                return;
            }
            hi = lo;
        }
    }

    private void resetHiveStability() {
        hiveTiltValid = false;
        hiveStable = false;
        hiveStableSinceNs = 0L;
        lastHiveSampleNs = 0L;
        hiveStableRefDeg = Double.NaN;
    }

    private boolean updateHiveStability(double hiveAngleDeg, long nowNs) {
        if (!hiveTiltValid
                || (nowNs - lastHiveSampleNs) > MAX_HIVE_GAP_NS
                || Math.abs(hiveAngleDeg - hiveStableRefDeg) > maxTiltChangeDeg) {
            hiveStableSinceNs = nowNs;
            hiveStableRefDeg = hiveAngleDeg;
            hiveTiltValid = true;
        }
        lastHiveSampleNs = nowNs;
        long reqNs = (long) (Math.max(0.0, hiveStableMs) * 1e6);
        hiveStable = (nowNs - hiveStableSinceNs) >= reqNs;
        return hiveStable;
    }

    private void updateAnomaly(long nowNs, boolean goodObs, double obsX, double obsY, double obsHdgRad,
                               double refX, double refY, double refHdg, boolean poseLost) {
        if (poseLost) {
            anomalyActive = true;
            anomalyReason = "POSE LOST";
            if (anomalySinceNs == 0L) anomalySinceNs = nowNs;
            anomalyLastSeenNs = nowNs;
            return;
        }
        if (anomalyActive && "POSE LOST".equals(anomalyReason)) {
            clearAnomaly();
        }
        if (goodObs) {
            double xyErr = (Double.isFinite(refX) && Double.isFinite(refY))
                    ? Math.hypot(obsX - refX, obsY - refY) : Double.NaN;
            double hdgErr = Double.isFinite(refHdg) ? angleDiffDeg(obsHdgRad, refHdg) : Double.NaN;
            if (Double.isFinite(xyErr)) errIn = xyErr;
            anomalyErrIn = xyErr;
            anomalyHdgErrDeg = hdgErr;

            boolean xyBad = Double.isFinite(xyErr) && xyErr >= anomalyWarnIn;
            boolean hdgBad = Double.isFinite(hdgErr) && hdgErr >= anomalyWarnDeg;
            boolean bad = xyBad || hdgBad;
            boolean clearlyGood = (!Double.isFinite(xyErr) || xyErr < anomalyWarnIn * 0.6)
                    && (!Double.isFinite(hdgErr) || hdgErr < anomalyWarnDeg * 0.6);

            if (bad) {
                if (anomalySinceNs == 0L) {
                    anomalySinceNs = nowNs;
                    anomalyBadFrames = 1;
                } else {
                    anomalyBadFrames++;
                }
                anomalyLastSeenNs = nowNs;
                String reason = (xyBad && hdgBad) ? String.format(Locale.US, "DIFF %.1fin/%.1fdeg", xyErr, hdgErr)
                        : xyBad ? String.format(Locale.US, "DIFF %.1fin", xyErr)
                        : String.format(Locale.US, "HDG %.1fdeg", hdgErr);
                long holdNs = (long) (Math.max(0.0, anomalyHoldSec) * 1e9);
                if (anomalyBadFrames >= 2 && (nowNs - anomalySinceNs) >= holdNs) {
                    anomalyActive = true;
                    anomalyReason = reason;
                }
            } else if (clearlyGood) {
                clearAnomaly();
            } else if (anomalyActive) {
                anomalyLastSeenNs = nowNs;
            } else {
                anomalySinceNs = 0L;
                anomalyBadFrames = 0;
            }
        } else if (!anomalyActive && anomalySinceNs != 0L && (nowNs - anomalyLastSeenNs) > ANOMALY_DROPOUT_GRACE_NS) {
            anomalySinceNs = 0L;
            anomalyBadFrames = 0;
        }
    }

    private void updateManualWindow(long nowNs, boolean isNewFrame, boolean freshValid, boolean goodObs,
                                    boolean hasM3g, double obsX, double obsY,
                                    double fullX, double fullY, double fullHdgRad, String blockWhy,
                                    double speedInS, double turnDegS, boolean poseLost) {
        if (!isChassisStill(speedInS, turnDegS, poseLost)) {
            resetManualWindow("chassis moving");
            return;
        }
        String why = blockWhy != null ? blockWhy : "no tags";
        if (manActive && (nowNs - manLastGoodNs) > MANUAL_DROPOUT_NS) {
            resetManualWindow(isNewFrame && !goodObs ? why : "no tags");
        }
        if (!freshValid) {
            if (!manActive) manBlockReason = "no tags";
            return;
        }
        if (!isNewFrame) {
            if (manActive && !manReady) {
                double elSec = Math.max(0.0, (nowNs - manStartNs) / 1e9);
                if (manCount >= MANUAL_MIN_FRAMES && elSec >= manualHoldSec) {
                    manReady = true;
                    manBlockReason = "ready";
                } else {
                    manBlockReason = waitText(elSec);
                }
            }
            return;
        }
        if (!goodObs) {
            if ("hive moving".equals(why)) {
                resetManualWindow(why);
            } else if (!manActive || !manReady) {
                manBlockReason = why;
            }
            return;
        }

        if (!manActive || hasM3g != manAnchorIsM3g) {
            startManualWindow(nowNs, hasM3g, obsX, obsY, fullX, fullY, fullHdgRad, waitText(0.0));
            return;
        }

        double meanX = hasM3g ? (manSumX / manM3gCount) : (manSumFullX / manCount);
        double meanY = hasM3g ? (manSumY / manM3gCount) : (manSumFullY / manCount);
        double xySpread = Math.max(Math.hypot(obsX - manAnchorX, obsY - manAnchorY),
                Math.hypot(obsX - meanX, obsY - meanY));
        double meanH = Math.atan2(manSumSinH, manSumCosH);
        double hSpread = Math.max(angleDiffDeg(fullHdgRad, manAnchorHdgRad), angleDiffDeg(fullHdgRad, meanH));
        if (xySpread > maxSpreadIn || hSpread > maxHeadingSpreadDeg) {
            startManualWindow(nowNs, hasM3g, obsX, obsY, fullX, fullY, fullHdgRad, "high spread");
            return;
        }

        manCount++;
        manSumFullX += fullX;
        manSumFullY += fullY;
        manSumSinH += Math.sin(fullHdgRad);
        manSumCosH += Math.cos(fullHdgRad);
        if (hasM3g) {
            manM3gCount++;
            manSumX += obsX;
            manSumY += obsY;
        }
        manLastGoodNs = nowNs;

        double elSec = Math.max(0.0, (nowNs - manStartNs) / 1e9);
        if (manCount >= MANUAL_MIN_FRAMES && elSec >= manualHoldSec) {
            manReady = true;
            manBlockReason = "ready";
        } else {
            manReady = false;
            manBlockReason = waitText(elSec);
        }
    }

    private void startManualWindow(long nowNs, boolean hasM3g, double obsX, double obsY,
                                   double fullX, double fullY, double fullHdgRad, String reason) {
        manActive = true;
        manReady = false;
        manStartNs = nowNs;
        manLastGoodNs = nowNs;
        manCount = 1;
        manAnchorIsM3g = hasM3g;
        manAnchorX = obsX;
        manAnchorY = obsY;
        manAnchorHdgRad = fullHdgRad;
        manSumFullX = fullX;
        manSumFullY = fullY;
        manSumSinH = Math.sin(fullHdgRad);
        manSumCosH = Math.cos(fullHdgRad);
        if (hasM3g) {
            manM3gCount = 1;
            manSumX = obsX;
            manSumY = obsY;
        } else {
            manM3gCount = 0;
            manSumX = 0.0;
            manSumY = 0.0;
        }
        manBlockReason = reason;
    }

    private String waitText(double elSec) {
        return String.format(Locale.US, "hold %.1f/%.1fs", Math.min(manualHoldSec, Math.max(0.0, elSec)), manualHoldSec);
    }

    private boolean isChassisStill(double speedInS, double turnDegS, boolean poseLost) {
        boolean speedOk = Double.isFinite(speedInS) ? (speedInS <= stillSpeedInS) : poseLost;
        boolean turnOk = Double.isFinite(turnDegS) ? (Math.abs(turnDegS) <= stillTurnDegS) : poseLost;
        return speedOk && turnOk;
    }

    private void resetManualWindow(String reason) {
        manActive = false;
        manReady = false;
        manCount = 0;
        manM3gCount = 0;
        manAnchorIsM3g = false;
        manStartNs = 0L;
        manBlockReason = reason;
    }

    /**
     * Operator-triggered manual pose reset. Returns {xIn, yIn, headingRad} when a clean stationary
     * window is ready, or null if blocked.
     */
    public double[] snapPose(double curHeadingRad, boolean poseLost, long nowNs) {
        if (!readyForManualReset(nowNs)) return null;
        double meanHdg = Math.atan2(manSumSinH, manSumCosH);
        boolean useVisHdg = poseLost || !Double.isFinite(curHeadingRad)
                || angleDiffDeg(meanHdg, curHeadingRad) >= headingResetMinDeg;
        boolean useM3g = !useVisHdg && manM3gCount >= MANUAL_MIN_FRAMES;
        double outX = useM3g ? (manSumX / manM3gCount) : (manSumFullX / manCount);
        double outY = useM3g ? (manSumY / manM3gCount) : (manSumFullY / manCount);
        double outH = useVisHdg ? meanHdg : curHeadingRad;
        if (!Double.isFinite(outX) || !Double.isFinite(outY) || !Double.isFinite(outH)) return null;

        lastResetErrIn = (Double.isFinite(lastOdoX) && Double.isFinite(lastOdoY))
                ? Math.hypot(outX - lastOdoX, outY - lastOdoY) : Double.NaN;
        lastResetKind = useVisHdg ? "MAN-FULL" : (useM3g ? "MAN-XY(M3g)" : "MAN-XY");
        resets++;
        clearAnomaly();
        resetManualWindow(waitText(0.0));
        return new double[] {outX, outY, outH};
    }

    public double[] snapPose() {
        long now = (ll != null) ? System.nanoTime() : lastNowNs;
        return snapPose(lastHeadingRad, lastPoseLost, now);
    }

    public void clearAnomaly() {
        anomalyActive = false;
        anomalyReason = "";
        anomalySinceNs = 0L;
        anomalyBadFrames = 0;
    }

    // ---- Pure geometry helpers

    static int hiveCluster(int id) {
        return (id >= 30 && id <= 45) ? ((id - 30) / 4) : -1;
    }

    static boolean tagsAllowedForHive(int[] tagIds, Alliance alliance) {
        if (tagIds == null || tagIds.length == 0) return true;
        int firstSide = -1;
        for (int id : tagIds) {
            int c = hiveCluster(id);
            if (c < 0) return false;
            if (alliance == Alliance.RED && c > 1) return false;
            if (alliance == Alliance.BLUE && c < 2) return false;
            int side = (c <= 1) ? 0 : 1;
            if (firstSide < 0) firstSide = side;
            else if (side != firstSide) return false;
        }
        return true;
    }

    static boolean hasUpHiveTag(int[] tagIds, Alliance alliance, double hiveTiltDeg) {
        if (tagIds == null || tagIds.length == 0) return true;
        int upCluster;
        if (alliance == Alliance.RED) {
            upCluster = hiveTiltDeg > 0.0 ? 0 : 1;
        } else if (alliance == Alliance.BLUE) {
            upCluster = hiveTiltDeg > 0.0 ? 3 : 2;
        } else {
            int c0 = hiveCluster(tagIds[0]);
            if (c0 < 0) return false;
            upCluster = (c0 <= 1) ? (hiveTiltDeg > 0.0 ? 0 : 1) : (hiveTiltDeg > 0.0 ? 3 : 2);
        }
        for (int id : tagIds) {
            if (hiveCluster(id) == upCluster) return true;
        }
        return false;
    }

    public static double[] solveHiveFlatPose(double xM, double yM, double zM,
                                             double rollDeg, double pitchDeg, double yawDeg) {
        if (!Double.isFinite(xM) || !Double.isFinite(yM) || !Double.isFinite(zM)
                || !Double.isFinite(rollDeg) || !Double.isFinite(pitchDeg) || !Double.isFinite(yawDeg)) {
            return null;
        }
        double h = HIVE_PIVOT_HEIGHT_M;
        double a = xM;
        double b = zM - h;
        double cVal = -h;
        double radius = Math.hypot(a, b);
        if (radius < h - 1e-9) return null;

        double alpha = Math.asin(Math.max(-1.0, Math.min(1.0, cVal / radius)));
        double base = Math.atan2(b, a);
        double[] roots = {alpha - base, Math.PI - alpha - base};

        double yaw = Math.toRadians(yawDeg);
        double pitch = Math.toRadians(pitchDeg);
        double roll = Math.toRadians(rollDeg);
        double cy = Math.cos(yaw), sy = Math.sin(yaw);
        double cp = Math.cos(pitch), sp = Math.sin(pitch);
        double cr = Math.cos(roll), sr = Math.sin(roll);

        double r00 = cy * cp;
        double r10 = sy * cp;
        double r20 = -sp;
        double r02 = cy * sp * cr + sy * sr;
        double r22 = cp * cr;

        double[] best = null;
        for (int i = 0; i < 2; i++) {
            double phi = Math.atan2(Math.sin(roots[i]), Math.cos(roots[i]));
            double phiDeg = Math.toDegrees(phi);
            if (Math.abs(phiDeg) > MAX_HIVE_TILT_DEG + TILT_TOL_DEG) continue;

            double cos = Math.cos(phi), sin = Math.sin(phi);
            double upZ = Math.max(-1.0, Math.min(1.0, sin * r02 + cos * r22));
            double levelErrDeg = Math.toDegrees(Math.acos(upZ));
            if (!Double.isFinite(levelErrDeg) || levelErrDeg > MAX_LEVEL_ERR_DEG) continue;

            double outXM = xM * cos - zM * sin + h * sin;
            if (Math.abs(outXM) <= 1e-4) outXM = 0.0;
            double outYawDeg = Math.toDegrees(Math.atan2(r10, cos * r00 - sin * r20));
            if (!Double.isFinite(outXM) || !Double.isFinite(outYawDeg)) continue;

            if (best == null || levelErrDeg < best[4]) {
                best = new double[] {outXM, yM, outYawDeg, -phiDeg, levelErrDeg};
            }
        }
        return best;
    }

    public static double[] solveFixedTiltMt1(double xM, double yM, double zM,
                                             double rollDeg, double pitchDeg, double yawDeg, int tiltSign) {
        if (!Double.isFinite(xM) || !Double.isFinite(yM) || !Double.isFinite(zM)
                || !Double.isFinite(rollDeg) || !Double.isFinite(pitchDeg) || !Double.isFinite(yawDeg)
                || tiltSign == 0) {
            return null;
        }
        double theta = Math.toRadians(HIVE_FIXED_TILT_DEG * (tiltSign > 0 ? 1.0 : -1.0));
        double ct = Math.cos(theta), st = Math.sin(theta);
        double outXM = xM * ct + (zM - HIVE_PIVOT_HEIGHT_M) * st;
        if (Math.abs(outXM) <= 1e-4) outXM = 0.0;

        double yaw = Math.toRadians(yawDeg);
        double pitch = Math.toRadians(pitchDeg);
        double cy = Math.cos(yaw), sy = Math.sin(yaw);
        double cp = Math.cos(pitch), sp = Math.sin(pitch);
        double r00 = cy * cp;
        double r10 = sy * cp;
        double r20 = -sp;
        double outYawDeg = Math.toDegrees(Math.atan2(r10, ct * r00 + st * r20));
        if (!Double.isFinite(outXM) || !Double.isFinite(outYawDeg)) return null;
        return new double[] {outXM, yM, outYawDeg};
    }

    public static double[] solveGyroFixedXY(int[] tagIds, double[] tagRsX, double[] tagRsY, double[] tagRsZ,
                                            int tiltSign, double pedroHeadingRad, double rotDeg, double center,
                                            int requiredTags) {
        if (tagIds == null || tagRsX == null || tagRsY == null || tagRsZ == null
                || tagRsX.length != tagIds.length || tagRsY.length != tagIds.length || tagRsZ.length != tagIds.length
                || tiltSign == 0 || !Double.isFinite(pedroHeadingRad)
                || !Double.isFinite(rotDeg) || !Double.isFinite(center)) {
            return null;
        }
        double sumFlatX = 0.0, sumFlatY = 0.0, sumFlatZ = 0.0;
        double sumFwd = 0.0, sumLeft = 0.0;
        int count = 0;
        for (int i = 0; i < tagIds.length; i++) {
            int idx = tagIds[i] - 30;
            if (idx < 0 || idx >= HIVE_TAG_FLAT_X_M.length) continue;
            double rx = tagRsX[i], ry = tagRsY[i], rz = tagRsZ[i];
            if (!Double.isFinite(rx) || !Double.isFinite(ry) || !Double.isFinite(rz)) continue;
            if (rx == 0.0 && ry == 0.0 && rz == 0.0) continue;
            sumFlatX += HIVE_TAG_FLAT_X_M[idx];
            sumFlatY += HIVE_TAG_FLAT_Y_M[idx];
            sumFlatZ += HIVE_TAG_Z_M;
            sumFwd += rz;
            sumLeft += -rx;
            count++;
        }
        if (count < Math.max(1, requiredTags)) return null;

        double invN = 1.0 / count;
        double cX = sumFlatX * invN;
        double cY = sumFlatY * invN;
        double cZ = sumFlatZ * invN;
        double meanFwd = sumFwd * invN;
        double meanLeft = sumLeft * invN;

        double theta = Math.toRadians(HIVE_FIXED_TILT_DEG * (tiltSign > 0 ? 1.0 : -1.0));
        double ct = Math.cos(theta), st = Math.sin(theta);
        double tagFtcX = cX * ct + (cZ - HIVE_PIVOT_HEIGHT_M) * st;
        double tagFtcY = cY;

        double ftcYawRad = pedroHeadingRad - Math.toRadians(rotDeg);
        double cy = Math.cos(ftcYawRad), sy = Math.sin(ftcYawRad);
        double robFtcX = tagFtcX - (cy * meanFwd - sy * meanLeft);
        double robFtcY = tagFtcY - (sy * meanFwd + cy * meanLeft);
        if (!Double.isFinite(robFtcX) || !Double.isFinite(robFtcY)) return null;
        return toOurs(robFtcX, robFtcY, rotDeg, center);
    }

    public static double[] hiveTagFlatFtcM(int id) {
        int idx = id - 30;
        if (idx < 0 || idx >= HIVE_TAG_FLAT_X_M.length) return null;
        return new double[] {HIVE_TAG_FLAT_X_M[idx], HIVE_TAG_FLAT_Y_M[idx], HIVE_TAG_Z_M};
    }

    static boolean isPopulated(Pose3D p) {
        if (p == null) return false;
        Position pos = p.getPosition();
        YawPitchRollAngles ori = p.getOrientation();
        if (pos == null || ori == null) return false;
        double x = pos.x, y = pos.y, z = pos.z;
        double yaw = ori.getYaw(AngleUnit.DEGREES), pitch = ori.getPitch(AngleUnit.DEGREES), roll = ori.getRoll(AngleUnit.DEGREES);
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)
                || !Double.isFinite(yaw) || !Double.isFinite(pitch) || !Double.isFinite(roll)) return false;
        return !(x == 0.0 && y == 0.0 && z == 0.0 && yaw == 0.0 && pitch == 0.0 && roll == 0.0);
    }

    public static double[] toOurs(double xM, double yM, double rotDeg, double center) {
        double a = Math.toRadians(rotDeg), xi = xM * M_TO_IN, yi = yM * M_TO_IN;
        return new double[] {center + xi * Math.cos(a) - yi * Math.sin(a), center + xi * Math.sin(a) + yi * Math.cos(a)};
    }

    public static double ourHeadingDeg(double ftcYawDeg, double rotDeg) {
        return wrap180(ftcYawDeg + rotDeg);
    }

    static double suggestRotDeg(double ourHeadingDeg, double ftcYawDeg) {
        double d = wrap180(ourHeadingDeg - ftcYawDeg);
        double r = 90.0 * Math.round(d / 90.0);
        return r < 0 ? r + 360.0 : r == 360.0 ? 0.0 : r;
    }

    static boolean onField(double x, double y, double wallMin, double wallMax) {
        return x >= wallMin - FIELD_MARGIN_IN && x <= wallMax + FIELD_MARGIN_IN
                && y >= wallMin - FIELD_MARGIN_IN && y <= wallMax + FIELD_MARGIN_IN;
    }

    static double angleDiffDeg(double radA, double radB) {
        return Math.abs(wrap180(Math.toDegrees(radA - radB)));
    }

    public static double wrap180(double d) {
        return ((d + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    // ---- Telemetry & getters

    public String line() {
        if (modeHere == Mode.OFF || (ll == null && !desk)) {
            return "LL[" + modeHere + "] " + status;
        }
        if (tags == 0) {
            if (anomalyActive) {
                return String.format(Locale.US, "LL[MT1] ANOMALY(%s) no tags", anomalyReason);
            }
            return "LL[MT1] no tags";
        }
        boolean ready = readyForManualReset(lastNowNs);
        String blockWhy = manualResetBlockReason(lastNowNs);
        String solverTag = lastObsUsedM3g ? "LL[M3g]" : "LL[MT1]";
        String hivePart = Double.isFinite(lastHiveTiltDeg) ? String.format(Locale.US, " hive=%+.0fdeg", lastHiveTiltDeg) : "";
        String s;
        if (anomalyActive) {
            s = ready
                    ? String.format(Locale.US, "%s ANOMALY(%s) %dt%s | READY for manual reset", solverTag, anomalyReason, tags, hivePart)
                    : String.format(Locale.US, "%s ANOMALY(%s) %dt%s | stop (%s)", solverTag, anomalyReason, tags, hivePart, blockWhy);
        } else {
            String errPart = Double.isFinite(errIn) ? String.format(Locale.US, " err=%.1fin", errIn) : "";
            String tail = ready ? "READY" : blockWhy;
            s = String.format(Locale.US, "%s OK %dt%s%s | %s", solverTag, tags, errPart, hivePart, tail);
        }
        double normRot = ((ftcRotDeg % 360.0) + 360.0) % 360.0;
        if (!Double.isNaN(suggestRot) && suggestRot != normRot) {
            s += String.format(Locale.US, " !!ftcRot %.0f?", suggestRot);
        }
        return s;
    }

    public int tags() { return tags; }
    public double llX() { return llX; }
    public double llY() { return llY; }
    public double llHeadingDeg() { return llHeadingDeg; }
    public double errorIn() { return errIn; }
    public double lastResetErrorIn() { return lastResetErrIn; }
    public String lastResetKind() { return lastResetKind; }
    public int resets() { return resets; }
    public boolean anomalyActive() { return anomalyActive; }
    public String anomalyReason() { return anomalyReason; }
    public double anomalyErrIn() { return anomalyErrIn; }
    public double anomalyHdgErrDeg() { return anomalyHdgErrDeg; }
    public double lastHiveTiltDeg() { return lastHiveTiltDeg; }
    public double lastLevelErrDeg() { return lastLevelErrDeg; }
    public boolean hiveStable() { return hiveStable; }

    private void populateEkfFrame(int botposeTagCount, double staleMs, double capMs, double tgtMs,
                                  int[] tagIds, double[] tagRsX, double[] tagRsY, double[] tagRsZ,
                                  double[] tagCsDistM, double[] tagEdgeFrac,
                                  boolean allowed, boolean hasTagIds,
                                  double[] flatSol, double[] m3aPedro, double m3aHdgDeg,
                                  double center, double wallMin, double wallMax) {
        if (!hasTagIds || !allowed) return;
        boolean is2Plus = botposeTagCount >= 2 && tagIds.length >= 2;
        int nTags = is2Plus ? botposeTagCount : 1;
        int tiltSign = 0;
        double hTilt = Double.NaN;
        double lvlErr = Double.NaN;
        boolean hasM3a = false;
        double m3aX = Double.NaN, m3aY = Double.NaN, m3aHRad = Double.NaN;

        if (is2Plus) {
            if (flatSol == null) return;
            hTilt = flatSol[3];
            lvlErr = flatSol[4];
            if (Math.abs(hTilt) <= minHiveTiltDeg) return;
            tiltSign = hTilt > 0.0 ? 1 : -1;
            if (m3aPedro != null && Double.isFinite(m3aPedro[0]) && Double.isFinite(m3aPedro[1])
                    && Double.isFinite(m3aHdgDeg) && onField(m3aPedro[0], m3aPedro[1], wallMin, wallMax)) {
                hasM3a = true;
                m3aX = m3aPedro[0];
                m3aY = m3aPedro[1];
                m3aHRad = Math.toRadians(m3aHdgDeg);
            }
        } else {
            tiltSign = inferTiltSignFromRsY(tagIds, tagRsY, alliance);
            if (tiltSign == 0) return;
        }

        double sumFlatX = 0.0, sumFlatY = 0.0, sumFlatZ = 0.0;
        double sumFwd = 0.0, sumLeft = 0.0;
        double sumDist = 0.0;
        int rsCount = 0;
        int distCount = 0;
        double maxEdge = Double.NaN;
        boolean hasRsArrays = tagRsX != null && tagRsY != null && tagRsZ != null
                && tagRsX.length == tagIds.length && tagRsY.length == tagIds.length && tagRsZ.length == tagIds.length;
        boolean hasCsDist = tagCsDistM != null && tagCsDistM.length == tagIds.length;
        boolean hasEdge = tagEdgeFrac != null && tagEdgeFrac.length == tagIds.length;

        for (int i = 0; i < tagIds.length; i++) {
            int idx = tagIds[i] - 30;
            if (idx < 0 || idx >= HIVE_TAG_FLAT_X_M.length) continue;

            double dTagM = Double.NaN;
            if (hasCsDist && Double.isFinite(tagCsDistM[i]) && tagCsDistM[i] > 0.0) {
                dTagM = tagCsDistM[i];
            }
            if (hasEdge && Double.isFinite(tagEdgeFrac[i]) && tagEdgeFrac[i] >= 0.0) {
                maxEdge = Double.isNaN(maxEdge) ? tagEdgeFrac[i] : Math.max(maxEdge, tagEdgeFrac[i]);
            }

            if (hasRsArrays) {
                double rx = tagRsX[i], ry = tagRsY[i], rz = tagRsZ[i];
                if (Double.isFinite(rx) && Double.isFinite(ry) && Double.isFinite(rz)
                        && !(rx == 0.0 && ry == 0.0 && rz == 0.0)) {
                    sumFlatX += HIVE_TAG_FLAT_X_M[idx];
                    sumFlatY += HIVE_TAG_FLAT_Y_M[idx];
                    sumFlatZ += HIVE_TAG_Z_M;
                    sumFwd += rz;
                    sumLeft += -rx;
                    rsCount++;
                    if (!Double.isFinite(dTagM)) {
                        dTagM = Math.sqrt(rx * rx + ry * ry + rz * rz);
                    }
                }
            }
            if (Double.isFinite(dTagM) && dTagM > 0.0) {
                sumDist += dTagM;
                distCount++;
            }
        }

        boolean hasM3gBasis = rsCount >= 1;
        double tagFtcX = Double.NaN, tagFtcY = Double.NaN, meanFwd = Double.NaN, meanLeft = Double.NaN;
        if (hasM3gBasis) {
            double invN = 1.0 / rsCount;
            double cX = sumFlatX * invN;
            double cY = sumFlatY * invN;
            double cZ = sumFlatZ * invN;
            meanFwd = sumFwd * invN;
            meanLeft = sumLeft * invN;
            double theta = Math.toRadians(HIVE_FIXED_TILT_DEG * (tiltSign > 0 ? 1.0 : -1.0));
            double ct = Math.cos(theta), st = Math.sin(theta);
            tagFtcX = cX * ct + (cZ - HIVE_PIVOT_HEIGHT_M) * st;
            tagFtcY = cY;
        }
        if (!hasM3a && !hasM3gBasis) return;

        double avgDist = distCount >= 1 ? (sumDist / distCount)
                : (Double.isFinite(lastRawAvgDistM) && lastRawAvgDistM > 0.0 ? lastRawAvgDistM : Double.NaN);

        ekfFrame.valid = true;
        ekfFrame.nTags = nTags;
        ekfFrame.m3gTagCount = rsCount;
        ekfFrame.staleMs = staleMs;
        ekfFrame.captureMs = capMs;
        ekfFrame.targetingMs = tgtMs;
        ekfFrame.avgDistM = avgDist;
        ekfFrame.maxEdgeFrac = maxEdge;
        ekfFrame.hiveTiltDeg = hTilt;
        ekfFrame.levelErrDeg = lvlErr;
        ekfFrame.tiltSign = tiltSign;
        ekfFrame.hasM3a = hasM3a;
        ekfFrame.m3aXIn = m3aX;
        ekfFrame.m3aYIn = m3aY;
        ekfFrame.m3aHdgRad = m3aHRad;
        ekfFrame.hasM3gBasis = hasM3gBasis;
        ekfFrame.tagFtcX = tagFtcX;
        ekfFrame.tagFtcY = tagFtcY;
        ekfFrame.meanFwdM = meanFwd;
        ekfFrame.meanLeftM = meanLeft;
        ekfFrame.ftcRotDeg = ftcRotDeg;
        ekfFrame.fieldCenterIn = center;
        ekfFrame.wallMinIn = wallMin;
        ekfFrame.wallMaxIn = wallMax;
    }

    /**
     * Infers HIVE tilt sign (+1 or -1) directly from -tgt_rs_y height above floor (m).
     * UP cell >= 1.18 m, DOWN cell <= 0.98 m, mid-band (~1.08 m) abstains (returns 0).
     */
    public static int inferTiltSignFromRsY(int[] tagIds, double[] tagRsY, Alliance alliance) {
        if (tagIds == null || tagRsY == null || tagIds.length == 0 || tagRsY.length != tagIds.length) return 0;
        int vote = 0;
        for (int i = 0; i < tagIds.length; i++) {
            int c = hiveCluster(tagIds[i]);
            if (c < 0) continue;
            if (alliance == Alliance.RED && c > 1) continue;
            if (alliance == Alliance.BLUE && c < 2) continue;
            double ry = tagRsY[i];
            if (!Double.isFinite(ry)) continue;
            double zM = -ry;
            boolean isB = (c == 0 || c == 3);
            int v = 0;
            if (zM >= ONE_TAG_UP_MIN_Z_M) v = isB ? 1 : -1;
            else if (zM <= ONE_TAG_DOWN_MAX_Z_M) v = isB ? -1 : 1;
            if (v != 0) {
                if (vote == 0) vote = v;
                else if (vote != v) return 0;
            }
        }
        return vote;
    }

    public EkfFrame lastEkfFrame() { return ekfFrame; }
    public LLResult lastRawResult() { return lastRawResult; }
    public boolean lastObsOk() { return lastFrameGoodObs; }
    public boolean lastObsUsedM3g() { return lastObsUsedM3g; }

    public boolean readyForManualReset(long nowNs) {
        if (modeHere == Mode.OFF || (ll == null && !desk)) return false;
        return manReady && manActive && (nowNs - manLastGoodNs) <= MANUAL_DROPOUT_NS;
    }

    public String manualResetBlockReason(long nowNs) {
        if (modeHere == Mode.OFF || (ll == null && !desk)) return "LL off";
        if (readyForManualReset(nowNs)) return "ready";
        if (manActive && (nowNs - manLastGoodNs) > MANUAL_DROPOUT_NS) return "no tags";
        return manBlockReason;
    }
}
