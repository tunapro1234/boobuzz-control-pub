package org.firstinspires.ftc.teamcode.localizers;

/**
 * Pure-Java 8 3-state Collision-Aware Adaptive Extended Kalman Filter (EKF) for FTC 25577 (Zaganos).
 *
 * Zero FTC SDK, Android, or Pedro Pathing dependencies so the exact production filter runs identically
 * on the Control Hub and in desktop JVM backtests against recorded match CSV logs.
 *
 * State: x = [x_in, y_in, heading_rad]^T in Pedro Pathing field coordinates (inches, radians).
 * Covariance: 3x3 symmetric matrix P updated with Joseph form for numerical stability.
 *
 * Key properties (empirically calibrated & validated on 24 recorded BIOBUZZ sessions):
 *   1. Delta-based SE(2) predict in EKF heading frame (never writes vision corrections back to Pinpoint over I2C).
 *   2. Zero-allocation 64-entry pose history ring buffer (~1.3 s at 50 Hz) for exact latency compensation
 *      at t_cap = t_now - clamp(capture_ms + targeting_ms + stale_ms + 5 ms, 0, 250 ms), rejecting frames
 *      captured before resetPose or older than history.
 *   3. Ultra-low steady Q_drive matching measured Pinpoint precision (0.22"/sqrt(100 in), 0.35 deg/sqrt(100 in)).
 *   4. 3-Channel Adaptive Covariance Inflation:
 *        - Ch1 (PoseGuard health): COAST entry -> soft-inflate (+2.5"/+2.0 deg, capped <= 4.5"/4.5 deg);
 *          LOST -> hard-inflate (+15"/+20 deg).
 *        - Ch2 (80 ms Kinematic Impact Detector): |dv|/dt > 480 in/s^2 or |domega|/dt > 3000 deg/s^2
 *          (0.4 s cooldown) -> soft-inflate (+3.0"/+2.5 deg, capped <= 4.5"/4.5 deg).
 *        - Ch3 (2-Frame Mutual-Agreement CUSUM): 2 consecutive rejected 2+tag M3a frames (0.06-0.80 s apart,
 *          no accepted frame between) mutually agreeing within (2.5" + 0.10*|ds_odom|) in candidate-rotated
 *          SE(2) frame and 4.0 deg heading -> hard-inflate (+25"/+45 deg) and accept immediately.
 *   5. 4-Factor Adaptive Limelight Measurement Noise R (tag count, tag distance, frame corner/edge fraction,
 *      and exponentially-decayed ~150 ms recent chassis linear/angular speed):
 *        - 2+tag (BOTH UP & DOWN cells, |hiveTilt| > 23 deg, levelErr <= 10 deg): M3a heading; M3g(theta_hat) XY
 *          when |theta_M3a - theta_hat| <= 6 deg and sqrt(P_theta) <= 4 deg, else M3a XY.
 *        - 1-tag (ONLY when sqrt(P_theta) <= 3.5 deg and -tgt_rs_y unambiguously UP >= 1.18 m or DOWN <= 0.98 m):
 *          M3g(theta_hat) XY ONLY; heading gain row strictly zeroed so neither h nor P[2][2] is altered.
 */
public final class AdaptiveEkf {
    public static final double M_TO_IN = 39.37007874015748;
    public static final double FIELD_MARGIN_IN = 6.0;

    // Ring-buffer capacities (zero per-loop allocation)
    public static final int HIST_CAP = 64;
    private static final int VEL_CAP = 16;

    // Initial / reset uncertainty
    public static final double INIT_SIG_XY_IN = 1.5;
    public static final double INIT_SIG_HDG_DEG = 1.5;

    // Steady process noise Q_drive (calibrated to Pinpoint precision)
    private static final double Q_XY_100IN = 0.22;
    private static final double Q_XY_SEC = 0.02;
    private static final double Q_XY_TURN = 0.08;
    private static final double Q_HDG_100IN_DEG = 0.35;
    private static final double Q_HDG_SEC_DEG = 0.04;

    // 4-factor adaptive measurement noise R (1-axis sigma)
    // Factor 1: tag count
    public static final double R_3TAG_XY_IN = 0.90;
    public static final double R_2TAG_XY_IN = 1.2;
    public static final double R_1TAG_XY_IN = 2.2;
    public static final double R_M3A_XY_IN = 2.6;
    public static final double R_2TAG_HDG_DEG = 2.0;
    public static final double R_3TAG_HDG_DEG = 1.5;
    // Factor 2: distance to tags (smooth quadratic beyond 1.5 m, capped <= 3.0)
    public static final double R_DIST_REF_M = 1.5;
    public static final double R_DIST_QUAD = 0.12;
    public static final double R_DIST_MAX_FAC = 3.0;
    // Factor 3: camera frame edge/corner fraction (smooth quadratic beyond 0.50, capped <= 3.0)
    public static final double R_EDGE_REF_FRAC = 0.50;
    public static final double R_EDGE_QUAD = 1.2;
    public static final double R_EDGE_MAX_FAC = 3.0;
    // Factor 4: recent chassis speed (~150 ms exponential decay of peak linear & angular speed)
    public static final double RECENT_SPEED_TAU_SEC = 0.15;
    public static final double R_SPEED_SLOPE = 0.012;
    public static final double R_TURN_SLOPE = 0.004;

    public static final double EXTRA_LAT_MS = 5.0;
    public static final double MAX_LAT_MS = 250.0;
    public static final double MAX_STALE_MS = 100.0;
    private static final double HIST_OLDEST_SLOP_SEC = 0.005;

    // Gating & M3g/M3a switching
    public static final double MAHA_GATE_XY = 3.0;
    public static final double MAHA_GATE_HDG = 3.0;
    public static final double MAX_INNOV_XY_NORMAL = 10.0;
    public static final double HIGH_UNC_XY_IN = 6.0;
    public static final double M3A_SWITCH_HDG_DIFF_DEG = 6.0;
    public static final double M3A_SWITCH_HDG_SIG_DEG = 4.0;
    public static final double ONE_TAG_MAX_HDG_SIG_DEG = 3.5;

    // Adaptive Channel 1 & 2 (PoseGuard health + 80 ms kinematic impact detector)
    public static final double A80_THRESH_IPS2 = 480.0;
    public static final double AA80_THRESH_DPS2 = 3000.0;
    public static final double IMPACT_COOLDOWN_SEC = 0.40;
    public static final double INFLATE_IMPACT_XY_IN = 3.0;
    public static final double INFLATE_IMPACT_HDG_DEG = 2.5;
    public static final double INFLATE_COAST_XY_IN = 2.5;
    public static final double INFLATE_COAST_HDG_DEG = 2.0;
    public static final double INFLATE_SOFT_CAP_XY_IN = 4.5;
    public static final double INFLATE_SOFT_CAP_HDG_DEG = 4.5;
    public static final double INFLATE_LOST_XY_IN = 15.0;
    public static final double INFLATE_LOST_HDG_DEG = 20.0;
    public static final double HARD_CAP_XY_IN = 40.0;
    public static final double HARD_CAP_HDG_DEG = 90.0;

    // Adaptive Channel 3 (2-frame mutual-agreement CUSUM)
    public static final double CUSUM_XY_AGREE_IN = 2.5;
    public static final double CUSUM_ODOM_RADIUS_FRAC = 0.10;
    public static final double CUSUM_HDG_AGREE_DEG = 4.0;
    public static final double CUSUM_MIN_DT_SEC = 0.06;
    public static final double CUSUM_MAX_DT_SEC = 0.80;
    public static final double CUSUM_INFLATE_XY_IN = 25.0;
    public static final double CUSUM_INFLATE_HDG_DEG = 45.0;

    // State [x_in, y_in, h_rad] and 3x3 covariance P
    private boolean initialized = false;
    private boolean allowExternalReset = false;
    private double x = 0.0, y = 0.0, h = 0.0;
    private final double[][] P = new double[3][3];
    private final double[][] scratchA = new double[3][3];
    private final double[][] scratchB = new double[3][3];
    private final double[][] scratchK = new double[3][3];
    private final double[][] scratchIkh = new double[3][3];
    private final double[] lookupOut = new double[5]; // {hx, hy, hh, recentSp, recentTnDeg}

    // Previous odometry sample for delta-based SE(2) predict
    private boolean prevOdomValid = false;
    private double prevOx = 0.0, prevOy = 0.0, prevOh = 0.0;
    private boolean prevTValid = false;
    private double prevT = 0.0;
    private PoseGuard.State prevGuard = PoseGuard.State.OK;
    private double recentLinSpeedInS = 0.0;
    private double recentOmegaRadS = 0.0;
    private boolean hasImpactT = false;
    private double lastImpactT = 0.0;

    // 64-entry zero-allocation pose history ring buffer
    private final double[] histT = new double[HIST_CAP];
    private final double[] histX = new double[HIST_CAP];
    private final double[] histY = new double[HIST_CAP];
    private final double[] histH = new double[HIST_CAP];
    private final double[] histSp = new double[HIST_CAP];
    private final double[] histTn = new double[HIST_CAP];
    private int histHead = 0;
    private int histSize = 0;

    // 16-entry zero-allocation velocity ring buffer for 80 ms impact detector
    private final double[] velT = new double[VEL_CAP];
    private final double[] velVx = new double[VEL_CAP];
    private final double[] velVy = new double[VEL_CAP];
    private final double[] velTn = new double[VEL_CAP];
    private final boolean[] velOk = new boolean[VEL_CAP];
    private int velHead = 0;
    private int velSize = 0;

    // Channel 3 CUSUM candidate (prior rejected 2+tag M3a frame)
    private boolean hasCandRej = false;
    private double candT = 0.0;
    private double candM3aX = 0.0, candM3aY = 0.0, candM3aH = 0.0;
    private double candHx = 0.0, candHy = 0.0, candHh = 0.0;

    // Diagnostics / telemetry counters
    private int updatesAccepted = 0;
    private int updatesRejected = 0;
    private int impactTriggers = 0;
    private int coastTriggers = 0;
    private int cusumTriggers = 0;
    private double lastJumpIn = 0.0;
    private double lastHdgJumpDeg = 0.0;
    private double lastVisionSigmaXyIn = Double.NaN;
    private double lastVisionSigmaHdgDeg = Double.NaN;

    public AdaptiveEkf() {
        resetCovariance(INIT_SIG_XY_IN, INIT_SIG_HDG_DEG);
    }

    /**
     * Controls whether large unannounced raw-odometry jumps reset the EKF state directly to the
     * raw sample. Default is {@code false} on the robot so PoseGuard COAST/LOST recovery never
     * wipes accumulated EKF vision corrections; enable ({@code true}) only for offline CSV replay
     * logs that contain unannounced manual wall resets.
     */
    public void setAllowExternalReset(boolean allow) {
        this.allowExternalReset = allow;
    }

    public boolean isAllowExternalReset() {
        return allowExternalReset;
    }

    public boolean isInitialized() {
        return initialized;
    }

    /** Clears filter state (e.g. on localizer reset before next setPose / first predict). */
    public void clear() {
        initialized = false;
        prevOdomValid = false;
        prevTValid = false;
        prevGuard = PoseGuard.State.OK;
        recentLinSpeedInS = 0.0;
        recentOmegaRadS = 0.0;
        histHead = 0;
        histSize = 0;
        velHead = 0;
        velSize = 0;
        hasCandRej = false;
        hasImpactT = false;
        lastImpactT = 0.0;
        lastVisionSigmaXyIn = Double.NaN;
        lastVisionSigmaHdgDeg = Double.NaN;
        resetCovariance(INIT_SIG_XY_IN, INIT_SIG_HDG_DEG);
    }

    /** Explicit pose reset (setPose / start pose / manual reset): resets state, covariance, and history cleanly. */
    public void resetPose(double xIn, double yIn, double headingRad, double nowSec) {
        if (!Double.isFinite(xIn) || !Double.isFinite(yIn) || !Double.isFinite(headingRad)) return;
        double hWrap = wrapRad(headingRad);
        this.x = xIn;
        this.y = yIn;
        this.h = hWrap;
        this.initialized = true;
        this.prevOx = xIn;
        this.prevOy = yIn;
        this.prevOh = hWrap;
        this.prevOdomValid = true;
        if (Double.isFinite(nowSec)) {
            this.prevT = nowSec;
            this.prevTValid = true;
        } else {
            this.prevTValid = false;
        }
        this.prevGuard = PoseGuard.State.OK;
        this.recentLinSpeedInS = 0.0;
        this.recentOmegaRadS = 0.0;
        this.histHead = 0;
        this.histSize = 0;
        this.velHead = 0;
        this.velSize = 0;
        this.hasCandRej = false;
        this.hasImpactT = false;
        this.lastImpactT = 0.0;
        resetCovariance(INIT_SIG_XY_IN, INIT_SIG_HDG_DEG);
        if (Double.isFinite(nowSec)) {
            pushHist(nowSec, this.x, this.y, this.h, 0.0, 0.0);
        }
    }

    private void resetCovariance(double sigXyIn, double sigHdgDeg) {
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) P[i][j] = 0.0;
        }
        double vXy = sigXyIn * sigXyIn;
        double vH = Math.toRadians(sigHdgDeg);
        P[0][0] = vXy;
        P[1][1] = vXy;
        P[2][2] = vH * vH;
    }

    /**
     * Predict step driven by clean guarded Pinpoint pose + velocity.
     * Computes heading-rotated SE(2) delta so Pinpoint increments rotate in the EKF heading frame.
     */
    public void predict(double tSec, double ox, double oy, double ohRad,
                        double vx, double vy, double omegaRadS, PoseGuard.State guardState) {
        if (!Double.isFinite(tSec) || !Double.isFinite(ox) || !Double.isFinite(oy) || !Double.isFinite(ohRad)) {
            return;
        }
        double oh = wrapRad(ohRad);
        double vxSafe = Double.isFinite(vx) ? vx : 0.0;
        double vySafe = Double.isFinite(vy) ? vy : 0.0;
        double omSafe = Double.isFinite(omegaRadS) ? omegaRadS : 0.0;
        PoseGuard.State gs = guardState != null ? guardState : PoseGuard.State.OK;

        double dt = prevTValid ? Math.max(0.0, Math.min(0.25, tSec - prevT)) : 0.02;
        double sp = Math.hypot(vxSafe, vySafe);
        double tnDeg = Math.toDegrees(omSafe);
        double absOmRad = Math.abs(omSafe);

        // Factor 4 state: exponential-decay peak chassis linear & angular speed over ~150 ms
        double decay = Math.exp(-dt / RECENT_SPEED_TAU_SEC);
        recentLinSpeedInS = Math.max(sp, recentLinSpeedInS * decay);
        recentOmegaRadS = Math.max(absOmRad, recentOmegaRadS * decay);
        double recentTnDeg = Math.toDegrees(recentOmegaRadS);

        if (!initialized || !prevOdomValid) {
            x = ox;
            y = oy;
            h = oh;
            initialized = true;
            prevOx = ox;
            prevOy = oy;
            prevOh = oh;
            prevOdomValid = true;
            prevT = tSec;
            prevTValid = true;
            prevGuard = gs;
            resetCovariance(INIT_SIG_XY_IN, INIT_SIG_HDG_DEG);
            pushHist(tSec, x, y, h, recentLinSpeedInS, recentTnDeg);
            pushVel(tSec, vxSafe, vySafe, tnDeg, gs == PoseGuard.State.OK);
            return;
        }

        double dox = ox - prevOx;
        double doy = oy - prevOy;
        double doh = wrapRad(oh - prevOh);

        double maxStepIn = Math.max(6.0, 120.0 * dt);
        double maxStepDeg = Math.max(25.0, 650.0 * dt);
        boolean hugeJump = Math.hypot(dox, doy) > maxStepIn || Math.abs(Math.toDegrees(doh)) > maxStepDeg;

        if (hugeJump && allowExternalReset) {
            // Offline CSV replay mode only: honor unannounced manual wall resets
            x = ox;
            y = oy;
            h = oh;
            resetCovariance(2.0, 2.0);
            histHead = 0;
            histSize = 0;
            velHead = 0;
            velSize = 0;
            hasCandRej = false;
            hasImpactT = false;
        } else if (hugeJump) {
            // Production robot mode (allowExternalReset == false): NEVER wipe EKF vision offset back
            // to drifted raw Pinpoint on COAST/LOST recovery; skip the glitch delta and soft-inflate P.
            inflateSoft(INFLATE_COAST_XY_IN, INFLATE_COAST_HDG_DEG);
            coastTriggers++;
        } else {
            // Rotate Pinpoint world delta from Pinpoint heading frame into EKF heading frame
            double dtheta = wrapRad(h - prevOh);
            double c = Math.cos(dtheta);
            double s = Math.sin(dtheta);
            double dx = c * dox - s * doy;
            double dy = s * dox + c * doy;

            x += dx;
            y += dy;
            h = wrapRad(h + doh);

            // Process noise Q_drive
            double ds = Math.hypot(dx, dy);
            double dth = Math.abs(doh);
            double qH100Rad = Math.toRadians(Q_HDG_100IN_DEG);
            double qHSRad = Math.toRadians(Q_HDG_SEC_DEG);

            double qXy = (Q_XY_100IN * Q_XY_100IN) * (ds / 100.0)
                    + (Q_XY_SEC * Q_XY_SEC) * dt
                    + (Q_XY_TURN * Q_XY_TURN) * dth;
            double qH = (qH100Rad * qH100Rad) * (ds / 100.0)
                    + (qHSRad * qHSRad) * dt;

            // P = F * P * F^T + diag(qXy, qXy, qH), with F = [[1,0,-dy],[0,1,dx],[0,0,1]]
            double p00 = P[0][0], p01 = P[0][1], p02 = P[0][2];
            double p11 = P[1][1], p12 = P[1][2], p22 = P[2][2];

            double n00 = p00 - 2.0 * dy * p02 + dy * dy * p22 + qXy;
            double n01 = p01 + dx * p02 - dy * p12 - dx * dy * p22;
            double n02 = p02 - dy * p22;
            double n11 = p11 + 2.0 * dx * p12 + dx * dx * p22 + qXy;
            double n12 = p12 + dx * p22;
            double n22 = p22 + qH;

            if (allFinite(n00, n01, n02, n11, n12, n22)) {
                P[0][0] = Math.max(1e-9, n00);
                P[0][1] = P[1][0] = n01;
                P[0][2] = P[2][0] = n02;
                P[1][1] = Math.max(1e-9, n11);
                P[1][2] = P[2][1] = n12;
                P[2][2] = Math.max(1e-9, n22);
            }

            // Channel 1: PoseGuard health (COAST / LOST)
            if (gs == PoseGuard.State.COAST && prevGuard == PoseGuard.State.OK) {
                inflateSoft(INFLATE_COAST_XY_IN, INFLATE_COAST_HDG_DEG);
                coastTriggers++;
            } else if (gs == PoseGuard.State.LOST && prevGuard != PoseGuard.State.LOST) {
                inflateHard(INFLATE_LOST_XY_IN, INFLATE_LOST_HDG_DEG);
                coastTriggers++;
            }

            // Channel 2: 80 ms windowed kinematic impact detector (pick sample closest to 80 ms in [55, 120] ms)
            if (gs == PoseGuard.State.OK && velSize >= 3
                    && (!hasImpactT || (tSec - lastImpactT) > IMPACT_COOLDOWN_SEC)) {
                int oldest = (velHead - velSize + VEL_CAP) % VEL_CAP;
                int bestIdx = -1;
                double bestErr = Double.POSITIVE_INFINITY;
                for (int k = 0; k < velSize; k++) {
                    int idx = (oldest + k) % VEL_CAP;
                    double dtW = tSec - velT[idx];
                    if (dtW >= 0.055 && dtW <= 0.12 && velOk[idx]) {
                        double err = Math.abs(dtW - 0.080);
                        if (err < bestErr) {
                            bestErr = err;
                            bestIdx = idx;
                        }
                    }
                }
                if (bestIdx >= 0) {
                    double dtW = tSec - velT[bestIdx];
                    double a80 = Math.hypot(vxSafe - velVx[bestIdx], vySafe - velVy[bestIdx]) / dtW;
                    double aa80 = Math.abs(tnDeg - velTn[bestIdx]) / dtW;
                    if (a80 > A80_THRESH_IPS2 || aa80 > AA80_THRESH_DPS2) {
                        inflateSoft(INFLATE_IMPACT_XY_IN, INFLATE_IMPACT_HDG_DEG);
                        impactTriggers++;
                        hasImpactT = true;
                        lastImpactT = tSec;
                    }
                }
            }
        }

        prevOx = ox;
        prevOy = oy;
        prevOh = oh;
        prevT = tSec;
        prevTValid = true;
        prevGuard = gs;
        pushHist(tSec, x, y, h, recentLinSpeedInS, recentTnDeg);
        pushVel(tSec, vxSafe, vySafe, tnDeg, gs == PoseGuard.State.OK);
    }

    /** Smooth distance scaling factor (>= 1.0, capped <= 3.0; 1.0 if avgDistM <= 0 or non-finite). */
    public static double distanceNoiseFactor(double avgDistM) {
        if (!Double.isFinite(avgDistM) || avgDistM <= 0.0) return 1.0;
        double over = Math.max(0.0, avgDistM - R_DIST_REF_M);
        return Math.min(R_DIST_MAX_FAC, 1.0 + R_DIST_QUAD * over * over);
    }

    /** Smooth camera edge/corner scaling factor (>= 1.0, capped <= 3.0; 1.0 if maxEdgeFrac <= 0 or non-finite). */
    public static double edgeNoiseFactor(double maxEdgeFrac) {
        if (!Double.isFinite(maxEdgeFrac) || maxEdgeFrac <= 0.0) return 1.0;
        double over = Math.max(0.0, maxEdgeFrac - R_EDGE_REF_FRAC);
        return Math.min(R_EDGE_MAX_FAC, 1.0 + R_EDGE_QUAD * over * over);
    }

    /** Smooth motion scaling factor from recent linear speed (in/s) and angular speed (deg/s). */
    public static double motionNoiseFactor(double linSpeedInS, double omegaDegS) {
        double sp = Double.isFinite(linSpeedInS) ? Math.max(0.0, linSpeedInS) : 0.0;
        double om = Double.isFinite(omegaDegS) ? Math.abs(omegaDegS) : 0.0;
        return 1.0 + R_SPEED_SLOPE * sp + R_TURN_SLOPE * om;
    }

    /** Base 1-axis XY sigma (inches) from effective tag count (1 -> 2.2", 2 -> 1.2", 3+ -> 0.90"). */
    public static double baseTagSigmaXyIn(int tagCount) {
        if (tagCount <= 1) return R_1TAG_XY_IN;
        if (tagCount == 2) return R_2TAG_XY_IN;
        return R_3TAG_XY_IN;
    }

    /** Base heading sigma (deg) for 2+tag MT1 (2 -> 2.0 deg, 3+ -> 1.5 deg). */
    public static double baseTagSigmaHdgDeg(int tagCount) {
        return tagCount >= 3 ? R_3TAG_HDG_DEG : R_2TAG_HDG_DEG;
    }

    /** Convenience overload for callers without separate m3gTagCount / maxEdgeFrac. */
    public boolean updateVision(double tSec, int nTags,
                                double staleMs, double captureMs, double targetingMs, double avgDistM,
                                boolean hasM3a, double m3aXIn, double m3aYIn, double m3aHdgRad,
                                boolean hasM3gBasis, double tagFtcX, double tagFtcY,
                                double meanFwdM, double meanLeftM,
                                double ftcRotDeg, double fieldCenterIn, double wallMinIn, double wallMaxIn) {
        return updateVision(tSec, nTags, nTags, staleMs, captureMs, targetingMs, avgDistM, Double.NaN,
                hasM3a, m3aXIn, m3aYIn, m3aHdgRad, hasM3gBasis, tagFtcX, tagFtcY,
                meanFwdM, meanLeftM, ftcRotDeg, fieldCenterIn, wallMinIn, wallMaxIn);
    }

    /**
     * Latency-compensated, 4-factor adaptive-R, Mahalanobis-gated, CUSUM-protected vision measurement update.
     *
     * @param tSec          Current monotonic time (seconds)
     * @param nTags         Number of AprilTags observed in botpose (>= 1)
     * @param m3gTagCount   Number of valid fiducials contributing to the M3g basis
     * @param staleMs       Limelight frame staleness (ms)
     * @param captureMs     Limelight capture latency (ms)
     * @param targetingMs   Limelight targeting pipeline latency (ms)
     * @param avgDistM      Mean distance (metres) from camera to used tags (<= 0 or NaN -> distFac = 1.0)
     * @param maxEdgeFrac   Worst-case normalized image edge/corner fraction [0..1.42] (<= 0 or NaN -> edgeFac = 1.0)
     * @param hasM3a        True if 2+tag fixed +/-30 deg MT1 pose is valid and on-field
     * @param m3aXIn        M3a Pedro X (in)
     * @param m3aYIn        M3a Pedro Y (in)
     * @param m3aHdgRad     M3a Pedro heading (rad)
     * @param hasM3gBasis   True if rotated tag centroid + robot-space mean vector are valid for M3g(theta_hat)
     * @param tagFtcX       Rotated visible tag centroid FTC X (m)
     * @param tagFtcY       Rotated visible tag centroid FTC Y (m)
     * @param meanFwdM      Mean tag robot-space +Z (m)
     * @param meanLeftM     Mean tag robot-space -X (m)
     * @param ftcRotDeg     FTC-to-Pedro frame rotation (deg, default -90)
     * @param fieldCenterIn Pedro field center (in, 72.0)
     * @param wallMinIn     Field wall min (in, 1.5)
     * @param wallMaxIn     Field wall max (in, 142.5)
     * @return true if the measurement was accepted and fused into the state.
     */
    public boolean updateVision(double tSec, int nTags, int m3gTagCount,
                                double staleMs, double captureMs, double targetingMs,
                                double avgDistM, double maxEdgeFrac,
                                boolean hasM3a, double m3aXIn, double m3aYIn, double m3aHdgRad,
                                boolean hasM3gBasis, double tagFtcX, double tagFtcY,
                                double meanFwdM, double meanLeftM,
                                double ftcRotDeg, double fieldCenterIn, double wallMinIn, double wallMaxIn) {
        if (!initialized || !Double.isFinite(tSec) || nTags < 1) return false;
        if (!Double.isFinite(staleMs) || staleMs > MAX_STALE_MS) return false;

        boolean is2Plus = nTags >= 2;
        double curSigHDeg = Math.toDegrees(Math.sqrt(Math.max(0.0, P[2][2])));
        if (!is2Plus) {
            if (!hasM3gBasis || curSigHDeg > ONE_TAG_MAX_HDG_SIG_DEG) return false;
        }

        double cl = Double.isFinite(captureMs) ? Math.max(0.0, captureMs) : 0.0;
        double tl = Double.isFinite(targetingMs) ? Math.max(0.0, targetingMs) : 0.0;
        double st = Math.max(0.0, staleMs);
        double latS = Math.max(0.0, Math.min(MAX_LAT_MS, cl + tl + st + EXTRA_LAT_MS)) / 1000.0;
        double tCap = tSec - latS;

        // Reject frames captured prior to resetPose or older than the history ring buffer
        if (!lookupHist(tCap, lookupOut)) {
            updatesRejected++;
            return false;
        }
        double hx = lookupOut[0];
        double hy = lookupOut[1];
        double hh = lookupOut[2];
        double spAtCap = lookupOut[3];
        double tnAtCap = lookupOut[4];

        // 4-factor adaptive R scaling
        double distFac = distanceNoiseFactor(avgDistM);
        double edgeFac = edgeNoiseFactor(maxEdgeFrac);
        double effSp = Math.max(spAtCap, recentLinSpeedInS);
        double effTnDeg = Math.max(tnAtCap, Math.toDegrees(recentOmegaRadS));
        double motFac = motionNoiseFactor(effSp, effTnDeg);

        boolean validM3a = is2Plus && hasM3a
                && Double.isFinite(m3aXIn) && Double.isFinite(m3aYIn) && Double.isFinite(m3aHdgRad)
                && onField(m3aXIn, m3aYIn, wallMinIn, wallMaxIn);

        boolean hasZh = false;
        double zHRad = 0.0;
        double sigHDeg = Double.NaN;
        double rHRad2 = 0.0;
        boolean useM3aXy = false;

        if (validM3a) {
            hasZh = true;
            zHRad = wrapRad(m3aHdgRad);
            double baseRH = baseTagSigmaHdgDeg(nTags);
            double hMotFac = 1.0 + 0.5 * R_SPEED_SLOPE * effSp + R_TURN_SLOPE * effTnDeg;
            sigHDeg = baseRH * distFac * edgeFac * hMotFac;
            double sigHRad = Math.toRadians(sigHDeg);
            rHRad2 = sigHRad * sigHRad;
            double hDiffDeg = Math.abs(Math.toDegrees(wrapRad(zHRad - hh)));
            if (hDiffDeg > M3A_SWITCH_HDG_DIFF_DEG || curSigHDeg > M3A_SWITCH_HDG_SIG_DEG) {
                useM3aXy = true;
            }
        }

        double zx, zy, sigXy;
        if (useM3aXy && validM3a) {
            zx = m3aXIn;
            zy = m3aYIn;
            sigXy = R_M3A_XY_IN * distFac * edgeFac * motFac;
        } else if (hasM3gBasis) {
            double ftcYawRad = hh - Math.toRadians(ftcRotDeg);
            double cy = Math.cos(ftcYawRad);
            double sy = Math.sin(ftcYawRad);
            double robFtcX = tagFtcX - (cy * meanFwdM - sy * meanLeftM);
            double robFtcY = tagFtcY - (sy * meanFwdM + cy * meanLeftM);
            double rotRad = Math.toRadians(ftcRotDeg);
            double cr = Math.cos(rotRad), sr = Math.sin(rotRad);
            double xi = robFtcX * M_TO_IN;
            double yi = robFtcY * M_TO_IN;
            zx = fieldCenterIn + xi * cr - yi * sr;
            zy = fieldCenterIn + xi * sr + yi * cr;
            if (!Double.isFinite(zx) || !Double.isFinite(zy) || !onField(zx, zy, wallMinIn, wallMaxIn)) {
                return false;
            }
            int effM3gTags = m3gTagCount > 0 ? m3gTagCount : nTags;
            sigXy = baseTagSigmaXyIn(effM3gTags) * distFac * edgeFac * motFac;
        } else if (validM3a) {
            zx = m3aXIn;
            zy = m3aYIn;
            sigXy = R_M3A_XY_IN * distFac * edgeFac * motFac;
        } else {
            return false;
        }

        lastVisionSigmaXyIn = sigXy;
        lastVisionSigmaHdgDeg = sigHDeg;

        double innovX = zx - hx;
        double innovY = zy - hy;
        double innovXy = Math.hypot(innovX, innovY);
        double innovH = hasZh ? wrapRad(zHRad - hh) : 0.0;

        // 2x2 Mahalanobis gate for XY
        double rXy2 = sigXy * sigXy;
        double s00 = P[0][0] + rXy2;
        double s01 = P[0][1];
        double s11 = P[1][1] + rXy2;
        double det2 = s00 * s11 - s01 * s01;
        if (!(det2 > 1e-12)) return false;
        double invDet2 = 1.0 / det2;
        double maha2 = (innovX * (s11 * innovX - s01 * innovY) + innovY * (-s01 * innovX + s00 * innovY)) * invDet2;
        double mahaXy = Math.sqrt(Math.max(0.0, maha2));

        boolean hOk = true;
        if (hasZh) {
            double sH = P[2][2] + rHRad2;
            double mahaH = Math.abs(innovH) / Math.sqrt(Math.max(1e-9, sH));
            hOk = (mahaH <= MAHA_GATE_HDG);
        }

        double sigPxy = Math.sqrt(Math.max(0.0, Math.max(P[0][0], P[1][1])));
        boolean xyOk = (mahaXy <= MAHA_GATE_XY) && (innovXy <= MAX_INNOV_XY_NORMAL || sigPxy > HIGH_UNC_XY_IN);

        // Channel 3: 2-frame mutual-agreement CUSUM desync detector (on consecutive rejected 2+tag M3a frames)
        if (is2Plus && (!xyOk || !hOk) && validM3a) {
            double m3aHWrap = wrapRad(m3aHdgRad);
            if (hasCandRej) {
                double dtC = tSec - candT;
                if (dtC >= CUSUM_MIN_DT_SEC && dtC <= CUSUM_MAX_DT_SEC) {
                    double dOdomX = hx - candHx;
                    double dOdomY = hy - candHy;
                    double dOdomH = wrapRad(hh - candHh);
                    double dOdomDist = Math.hypot(dOdomX, dOdomY);

                    double dthCand = wrapRad(candM3aH - candHh);
                    double cc = Math.cos(dthCand);
                    double ss = Math.sin(dthCand);
                    double predX = candM3aX + (cc * dOdomX - ss * dOdomY);
                    double predY = candM3aY + (ss * dOdomX + cc * dOdomY);
                    double predH = wrapRad(candM3aH + dOdomH);

                    double agreeXy = Math.hypot(m3aXIn - predX, m3aYIn - predY);
                    double agreeHDeg = Math.abs(Math.toDegrees(wrapRad(m3aHWrap - predH)));
                    double xyTol = CUSUM_XY_AGREE_IN + CUSUM_ODOM_RADIUS_FRAC * dOdomDist;

                    if (agreeXy <= xyTol && agreeHDeg <= CUSUM_HDG_AGREE_DEG) {
                        inflateHard(CUSUM_INFLATE_XY_IN, CUSUM_INFLATE_HDG_DEG);
                        cusumTriggers++;
                        hasCandRej = false;
                        zx = m3aXIn;
                        zy = m3aYIn;
                        sigXy = R_M3A_XY_IN * distFac * edgeFac * motFac;
                        lastVisionSigmaXyIn = sigXy;
                        rXy2 = sigXy * sigXy;
                        innovX = zx - hx;
                        innovY = zy - hy;
                        innovH = wrapRad(zHRad - hh);
                        xyOk = true;
                        hOk = true;
                    } else {
                        storeCandRej(tSec, m3aXIn, m3aYIn, m3aHWrap, hx, hy, hh);
                        updatesRejected++;
                        return false;
                    }
                } else {
                    storeCandRej(tSec, m3aXIn, m3aYIn, m3aHWrap, hx, hy, hh);
                    updatesRejected++;
                    return false;
                }
            } else {
                storeCandRej(tSec, m3aXIn, m3aYIn, m3aHWrap, hx, hy, hh);
                updatesRejected++;
                return false;
            }
        } else if (!xyOk) {
            updatesRejected++;
            return false;
        }

        // Any accepted frame clears the CUSUM candidate
        hasCandRej = false;

        // Joseph-form EKF measurement update (zero allocations)
        double oldX = x, oldY = y, oldH = h;
        double dxC, dyC, dhC;
        boolean full3D = (hasZh && hOk);
        double p22Before = P[2][2];

        if (full3D) {
            double a00 = P[0][0] + rXy2, a01 = P[0][1],        a02 = P[0][2];
            double a10 = P[1][0],        a11 = P[1][1] + rXy2, a12 = P[1][2];
            double a20 = P[2][0],        a21 = P[2][1],        a22 = P[2][2] + rHRad2;

            double c00 = a11 * a22 - a12 * a21;
            double c01 = -(a10 * a22 - a12 * a20);
            double c02 = a10 * a21 - a11 * a20;
            double det3 = a00 * c00 + a01 * c01 + a02 * c02;
            if (!Double.isFinite(det3) || Math.abs(det3) <= 1e-12) return false;
            double invDet3 = 1.0 / det3;

            double c10 = -(a01 * a22 - a02 * a21);
            double c11 = a00 * a22 - a02 * a20;
            double c12 = -(a00 * a21 - a01 * a20);
            double c20 = a01 * a12 - a02 * a11;
            double c21 = -(a00 * a12 - a02 * a10);
            double c22 = a00 * a11 - a01 * a10;

            scratchA[0][0] = c00 * invDet3; scratchA[0][1] = c10 * invDet3; scratchA[0][2] = c20 * invDet3;
            scratchA[1][0] = c01 * invDet3; scratchA[1][1] = c11 * invDet3; scratchA[1][2] = c21 * invDet3;
            scratchA[2][0] = c02 * invDet3; scratchA[2][1] = c12 * invDet3; scratchA[2][2] = c22 * invDet3;

            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    scratchK[i][j] = P[i][0] * scratchA[0][j] + P[i][1] * scratchA[1][j] + P[i][2] * scratchA[2][j];
                }
            }

            dxC = scratchK[0][0] * innovX + scratchK[0][1] * innovY + scratchK[0][2] * innovH;
            dyC = scratchK[1][0] * innovX + scratchK[1][1] * innovY + scratchK[1][2] * innovH;
            dhC = scratchK[2][0] * innovX + scratchK[2][1] * innovY + scratchK[2][2] * innovH;
            if (!allFinite(dxC, dyC, dhC)) return false;

            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    scratchIkh[i][j] = (i == j ? 1.0 : 0.0) - scratchK[i][j];
                }
            }

            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    scratchB[i][j] = scratchIkh[i][0] * P[0][j] + scratchIkh[i][1] * P[1][j] + scratchIkh[i][2] * P[2][j];
                }
            }

            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    double t1 = scratchB[i][0] * scratchIkh[j][0]
                            + scratchB[i][1] * scratchIkh[j][1]
                            + scratchB[i][2] * scratchIkh[j][2];
                    double t2 = scratchK[i][0] * rXy2 * scratchK[j][0]
                            + scratchK[i][1] * rXy2 * scratchK[j][1]
                            + scratchK[i][2] * rHRad2 * scratchK[j][2];
                    scratchA[i][j] = t1 + t2;
                }
            }
        } else {
            // 2D XY-only update: heading gain row strictly zeroed so cross-covariance P[2][0]/P[2][1]
            // never alters heading h or P[2][2] (prevents 1-tag M3g heading corruption).
            double u00 = P[0][0] + rXy2;
            double u01 = P[0][1];
            double u11 = P[1][1] + rXy2;
            double uDet = u00 * u11 - u01 * u01;
            if (!Double.isFinite(uDet) || uDet <= 1e-12) return false;
            double invU = 1.0 / uDet;
            double invS00 = u11 * invU;
            double invS01 = -u01 * invU;
            double invS11 = u00 * invU;

            scratchK[0][0] = P[0][0] * invS00 + P[0][1] * invS01;
            scratchK[0][1] = P[0][0] * invS01 + P[0][1] * invS11;
            scratchK[0][2] = 0.0;
            scratchK[1][0] = P[1][0] * invS00 + P[1][1] * invS01;
            scratchK[1][1] = P[1][0] * invS01 + P[1][1] * invS11;
            scratchK[1][2] = 0.0;
            scratchK[2][0] = 0.0;
            scratchK[2][1] = 0.0;
            scratchK[2][2] = 0.0;

            dxC = scratchK[0][0] * innovX + scratchK[0][1] * innovY;
            dyC = scratchK[1][0] * innovX + scratchK[1][1] * innovY;
            dhC = 0.0;
            if (!allFinite(dxC, dyC)) return false;

            for (int i = 0; i < 3; i++) {
                scratchIkh[i][0] = (i == 0 ? 1.0 : 0.0) - scratchK[i][0];
                scratchIkh[i][1] = (i == 1 ? 1.0 : 0.0) - scratchK[i][1];
                scratchIkh[i][2] = (i == 2 ? 1.0 : 0.0);
            }

            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    scratchB[i][j] = scratchIkh[i][0] * P[0][j] + scratchIkh[i][1] * P[1][j] + scratchIkh[i][2] * P[2][j];
                }
            }

            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    double t1 = scratchB[i][0] * scratchIkh[j][0]
                            + scratchB[i][1] * scratchIkh[j][1]
                            + scratchB[i][2] * scratchIkh[j][2];
                    double t2 = (scratchK[i][0] * scratchK[j][0] + scratchK[i][1] * scratchK[j][1]) * rXy2;
                    scratchA[i][j] = t1 + t2;
                }
            }
        }

        // Validate and commit symmetrized P_new
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                if (!Double.isFinite(scratchA[i][j])) return false;
            }
        }
        for (int i = 0; i < 3; i++) {
            P[i][i] = Math.max(1e-9, scratchA[i][i]);
            for (int j = i + 1; j < 3; j++) {
                double sym = 0.5 * (scratchA[i][j] + scratchA[j][i]);
                P[i][j] = P[j][i] = sym;
            }
        }
        if (!full3D) {
            P[2][2] = p22Before;
        }

        // Apply state correction (rotating post-t_cap odometry displacement by dhC if heading updated)
        double cosDh = Math.cos(dhC);
        double sinDh = Math.sin(dhC);
        boolean rotHist = full3D && Math.abs(dhC) > 1e-6;
        if (rotHist) {
            double rxNow = x - hx;
            double ryNow = y - hy;
            x = hx + dxC + (cosDh * rxNow - sinDh * ryNow);
            y = hy + dyC + (sinDh * rxNow + cosDh * ryNow);
        } else {
            x += dxC;
            y += dyC;
        }
        if (full3D) {
            h = wrapRad(h + dhC);
        }

        // Shift ring-buffer poses
        if (histSize > 0) {
            int oldest = (histHead - histSize + HIST_CAP) % HIST_CAP;
            for (int k = 0; k < histSize; k++) {
                int idx = (oldest + k) % HIST_CAP;
                if (rotHist && histT[idx] >= tCap) {
                    double rx = histX[idx] - hx;
                    double ry = histY[idx] - hy;
                    histX[idx] = hx + dxC + (cosDh * rx - sinDh * ry);
                    histY[idx] = hy + dyC + (sinDh * rx + cosDh * ry);
                } else {
                    histX[idx] += dxC;
                    histY[idx] += dyC;
                }
                if (full3D) {
                    histH[idx] = wrapRad(histH[idx] + dhC);
                }
            }
        }

        lastJumpIn = Math.hypot(x - oldX, y - oldY);
        lastHdgJumpDeg = full3D ? Math.abs(Math.toDegrees(wrapRad(h - oldH))) : 0.0;
        updatesAccepted++;
        return true;
    }

    private void storeCandRej(double tSec, double m3aX, double m3aY, double m3aH,
                              double hx, double hy, double hh) {
        hasCandRej = true;
        candT = tSec;
        candM3aX = m3aX;
        candM3aY = m3aY;
        candM3aH = m3aH;
        candHx = hx;
        candHy = hy;
        candHh = hh;
    }

    private void inflateSoft(double addXyIn, double addHdgDeg) {
        double capXy2 = INFLATE_SOFT_CAP_XY_IN * INFLATE_SOFT_CAP_XY_IN;
        double capHRad = Math.toRadians(INFLATE_SOFT_CAP_HDG_DEG);
        double capH2 = capHRad * capHRad;
        double addH = Math.toRadians(addHdgDeg);
        P[0][0] = Math.min(Math.max(P[0][0], capXy2), P[0][0] + addXyIn * addXyIn);
        P[1][1] = Math.min(Math.max(P[1][1], capXy2), P[1][1] + addXyIn * addXyIn);
        P[2][2] = Math.min(Math.max(P[2][2], capH2), P[2][2] + addH * addH);
    }

    private void inflateHard(double addXyIn, double addHdgDeg) {
        double maxXy2 = HARD_CAP_XY_IN * HARD_CAP_XY_IN;
        double maxHRad = Math.toRadians(HARD_CAP_HDG_DEG);
        double maxH2 = maxHRad * maxHRad;
        double addH = Math.toRadians(addHdgDeg);
        P[0][0] = Math.min(maxXy2, P[0][0] + addXyIn * addXyIn);
        P[1][1] = Math.min(maxXy2, P[1][1] + addXyIn * addXyIn);
        P[2][2] = Math.min(maxH2, P[2][2] + addH * addH);
    }

    private void pushHist(double t, double px, double py, double ph, double sp, double absTn) {
        if (histSize > 0) {
            int last = (histHead - 1 + HIST_CAP) % HIST_CAP;
            if (t < histT[last]) {
                histHead = 0;
                histSize = 0;
            } else if (t == histT[last]) {
                histX[last] = px;
                histY[last] = py;
                histH[last] = ph;
                histSp[last] = sp;
                histTn[last] = absTn;
                return;
            }
        }
        histT[histHead] = t;
        histX[histHead] = px;
        histY[histHead] = py;
        histH[histHead] = ph;
        histSp[histHead] = sp;
        histTn[histHead] = absTn;
        histHead = (histHead + 1) % HIST_CAP;
        if (histSize < HIST_CAP) histSize++;
    }

    private void pushVel(double t, double vx, double vy, double tnDeg, boolean ok) {
        velT[velHead] = t;
        velVx[velHead] = vx;
        velVy[velHead] = vy;
        velTn[velHead] = tnDeg;
        velOk[velHead] = ok;
        velHead = (velHead + 1) % VEL_CAP;
        if (velSize < VEL_CAP) velSize++;
    }

    private boolean lookupHist(double tCap, double[] out) {
        if (histSize == 0) return false;
        int oldest = (histHead - histSize + HIST_CAP) % HIST_CAP;
        int newest = (histHead - 1 + HIST_CAP) % HIST_CAP;
        if (tCap < histT[oldest] - HIST_OLDEST_SLOP_SEC) {
            return false;
        }
        if (histSize == 1 || tCap <= histT[oldest]) {
            out[0] = histX[oldest];
            out[1] = histY[oldest];
            out[2] = histH[oldest];
            out[3] = histSp[oldest];
            out[4] = histTn[oldest];
            return true;
        }
        if (tCap >= histT[newest]) {
            out[0] = histX[newest];
            out[1] = histY[newest];
            out[2] = histH[newest];
            out[3] = histSp[newest];
            out[4] = histTn[newest];
            return true;
        }
        int hi = newest;
        for (int step = 1; step < histSize; step++) {
            int lo = (newest - step + HIST_CAP) % HIST_CAP;
            if (histT[lo] <= tCap) {
                double dt = histT[hi] - histT[lo];
                if (dt <= 1e-9 || dt > 0.25) {
                    out[0] = histX[hi];
                    out[1] = histY[hi];
                    out[2] = histH[hi];
                    out[3] = histSp[hi];
                    out[4] = histTn[hi];
                    return true;
                }
                double a = (tCap - histT[lo]) / dt;
                out[0] = histX[lo] + a * (histX[hi] - histX[lo]);
                out[1] = histY[lo] + a * (histY[hi] - histY[lo]);
                out[2] = wrapRad(histH[lo] + a * wrapRad(histH[hi] - histH[lo]));
                out[3] = histSp[lo] + a * (histSp[hi] - histSp[lo]);
                out[4] = histTn[lo] + a * (histTn[hi] - histTn[lo]);
                return true;
            }
            hi = lo;
        }
        out[0] = x;
        out[1] = y;
        out[2] = h;
        out[3] = recentLinSpeedInS;
        out[4] = Math.toDegrees(recentOmegaRadS);
        return true;
    }

    /** Looks up historical EKF pose at tCap (seconds) into caller-supplied double[3] {x, y, hRad}. */
    public boolean lookupPoseAt(double tCap, double[] outXyh) {
        double[] tmp = new double[5];
        if (!lookupHist(tCap, tmp)) {
            outXyh[0] = x;
            outXyh[1] = y;
            outXyh[2] = h;
            return false;
        }
        outXyh[0] = tmp[0];
        outXyh[1] = tmp[1];
        outXyh[2] = tmp[2];
        return true;
    }

    public static double wrapRad(double rad) {
        double r = (rad + Math.PI) % (2.0 * Math.PI);
        if (r < 0.0) r += 2.0 * Math.PI;
        return r - Math.PI;
    }

    private static boolean onField(double xIn, double yIn, double wallMin, double wallMax) {
        return xIn >= wallMin - FIELD_MARGIN_IN && xIn <= wallMax + FIELD_MARGIN_IN
                && yIn >= wallMin - FIELD_MARGIN_IN && yIn <= wallMax + FIELD_MARGIN_IN;
    }

    private static boolean allFinite(double... vals) {
        for (double v : vals) {
            if (!Double.isFinite(v)) return false;
        }
        return true;
    }

    // ---- Getters & diagnostics
    public double x() { return x; }
    public double y() { return y; }
    public double headingRad() { return h; }
    public double headingDeg() { return Math.toDegrees(h); }
    public double sigmaXIn() { return Math.sqrt(Math.max(0.0, P[0][0])); }
    public double sigmaYIn() { return Math.sqrt(Math.max(0.0, P[1][1])); }
    public double sigmaXyIn() { return Math.sqrt(Math.max(0.0, 0.5 * (P[0][0] + P[1][1]))); }
    public double sigmaHeadingDeg() { return Math.toDegrees(Math.sqrt(Math.max(0.0, P[2][2]))); }
    public double covXHeading() { return P[0][2]; }
    public double covYHeading() { return P[1][2]; }
    public int updatesAccepted() { return updatesAccepted; }
    public int updatesRejected() { return updatesRejected; }
    public int impactTriggers() { return impactTriggers; }
    public int coastTriggers() { return coastTriggers; }
    public int cusumTriggers() { return cusumTriggers; }
    public double lastJumpIn() { return lastJumpIn; }
    public double lastHdgJumpDeg() { return lastHdgJumpDeg; }
    public double lastVisionSigmaXyIn() { return lastVisionSigmaXyIn; }
    public double lastVisionSigmaHdgDeg() { return lastVisionSigmaHdgDeg; }
    public double recentLinSpeedInS() { return recentLinSpeedInS; }
    public double recentOmegaDegS() { return Math.toDegrees(recentOmegaRadS); }
    public int historySize() { return histSize; }
    public boolean isCovarianceFinite() {
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                if (!Double.isFinite(P[i][j])) return false;
            }
        }
        return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h);
    }
}
