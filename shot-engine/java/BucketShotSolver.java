package org.firstinspires.ftc.teamcode.aim;

import java.util.Arrays;

/**
 * Horizontal cylindrical-bucket ballistic solver with M7 aerodynamics, RK4 integration (dt = 0.050 s),
 * cubic Hermite horizontal-plane crossing on the descending branch (vz < 0), and 3D Shoot-on-the-Move
 * drag cancellation.
 *
 * <p>Lazily builds and caches a compact (d, v_rad, hood) lookup table on INIT or whenever
 * configuration parameters change. Hot-path {@link #solveInto} / {@link #solveMoving} allocate zero objects.
 */
public final class BucketShotSolver {
    private BucketShotSolver() { }

    public static final double IN_TO_M = 0.0254;
    public static final double M_TO_IN = 1.0 / IN_TO_M;
    public static final double G_MPS2 = 9.81;

    // M7 aerodynamics (FIT_A competition calibration defaults; override via ensureBuilt/solveInto)
    public static final double KV_MAX = 0.218962;
    public static final double DKV = 0.062925;
    public static final double H_TAU = 10.0;
    public static final double THETA0_DEG = 79.88;
    public static final double THETA_SLOPE_DEG = -30.03;

    // Grid specification
    public static final double D_MIN_IN = 20.0;
    public static final double D_STEP_IN = 2.0;
    public static final int ND = 51; // 20 .. 120 in

    public static final double V_MIN_IN_S = -80.0;
    public static final double V_STEP_IN_S = 20.0;
    public static final int NV = 8;  // -80 .. +60 in/s

    public static final double H_MIN = 0.10;
    public static final double H_MAX = 0.78;
    public static final int NH = 7;
    public static final double H_STEP = (H_MAX - H_MIN) / (NH - 1);

    // Defaults & validity bounds
    public static final double DEFAULT_BUCKET_HEIGHT_IN = 18.0;
    public static final double DEFAULT_BUCKET_DIAMETER_IN = 14.0;
    public static final double DEFAULT_CD = 0.020;
    public static final double DEFAULT_LAUNCH_Z_IN = 10.0;
    public static final double BALL_RADIUS_IN = 1.4;

    public static final double MIN_RPM = 600.0;
    public static final double MAX_RPM = 2600.0;
    public static final double MAX_ENTRY_DEG = -35.0; // must enter descending at <= -35 deg
    public static final double MIN_ENTRY_DEG = -89.9;

    public static final double RK4_DT_SEC = 0.050;
    public static final double STILL_SPEED_IN_S = 3.0;
    public static final double MAX_TAN_RATIO = 0.75;

    private static final double MAX_AIM_BIAS = 0.85;
    private static final double CORNER_WEIGHT_EPS = 1e-5;
    private static final double FALLBACK_HOOD_STEP = 0.01;
    private static final int MAX_SOLVE_ITERS = 6;
    private static final double CONVERGE_RPM_TOL = 2.0;
    private static final double MAX_FLIGHT_TIME_S = 5.0;
    private static final double COARSE_RPM_STEP = 50.0;
    private static final double HOOD_OPT_SCAN_STEP = 0.02;
    public static final double OPT_HOOD_MIN = 0.25;
    private static final double OPT_SIGMA_RPM = 30.0;
    private static final double OPT_SIGMA_THETA_DEG = 1.0;

    /** Zero-allocation reusable result struct for stationary and moving bucket solves. */
    public static final class Result {
        public boolean valid;
        public String blockReason;
        public double distIn;
        public double vRadInS;
        public double vTanInS;
        public double vRadEffInS;
        public double hood;
        public double rpm;
        public double rpmMin;
        public double rpmMid;
        public double rpmMax;
        public double rpmTol;
        public double tofSec;
        public double entryDeg;
        public double leadYawDeg;
        public double horizSpeedInS;

        final double[] buf = new double[4];

        void fail(String reason, double d, double vRad, double vTan) {
            valid = false;
            blockReason = reason;
            distIn = d;
            vRadInS = vRad;
            vTanInS = vTan;
            vRadEffInS = Double.NaN;
            hood = Double.NaN;
            rpm = Double.NaN;
            rpmMin = Double.NaN;
            rpmMid = Double.NaN;
            rpmMax = Double.NaN;
            rpmTol = Double.NaN;
            tofSec = Double.NaN;
            entryDeg = Double.NaN;
            leadYawDeg = 0.0;
            horizSpeedInS = Double.NaN;
        }
    }

    static final class TableData {
        final double bucketHeightIn;
        final double bucketDiameterIn;
        final double rEffIn;
        final double cd;
        final double launchZIn;
        final double kvMax;
        final double dkv;
        final double hTau;
        final double theta0Deg;
        final double thetaSlopeDeg;

        final double dMin = D_MIN_IN;
        final double dStep = D_STEP_IN;
        final int nd = ND;
        final double dMax = D_MIN_IN + (ND - 1) * D_STEP_IN;

        final double vMin = V_MIN_IN_S;
        final double vStep = V_STEP_IN_S;
        final int nv = NV;
        final double vMax = V_MIN_IN_S + (NV - 1) * V_STEP_IN_S;

        final double hMin = H_MIN;
        final double hStep = H_STEP;
        final int nh = NH;
        final double hMax = H_MAX;

        final float[] hoodOpt;
        final float[] rpmMin;
        final float[] rpmMax;
        final float[] tof;
        final float[] entryDeg;

        final double minStatDistIn;
        final double maxStatDistIn;
        final double maxKvCosTheta;
        final long buildTimeMs;

        TableData(double bucketHeightIn, double bucketDiameterIn, double cd, double launchZIn,
                  double kvMax, double dkv, double hTau, double theta0Deg, double thetaSlopeDeg,
                  float[] hoodOpt, float[] rpmMin, float[] rpmMax, float[] tof, float[] entryDeg,
                  long buildTimeMs) {
            this.bucketHeightIn = bucketHeightIn;
            this.bucketDiameterIn = bucketDiameterIn;
            this.rEffIn = effectiveRadiusIn(bucketDiameterIn);
            this.cd = cd;
            this.launchZIn = launchZIn;
            this.kvMax = kvMax;
            this.dkv = dkv;
            this.hTau = hTau;
            this.theta0Deg = theta0Deg;
            this.thetaSlopeDeg = thetaSlopeDeg;
            this.hoodOpt = hoodOpt;
            this.rpmMin = rpmMin;
            this.rpmMax = rpmMax;
            this.tof = tof;
            this.entryDeg = entryDeg;
            this.buildTimeMs = buildTimeMs;

            double maxProd = 0.0;
            for (int k = 0; k < nh; k++) {
                double h = hMin + k * hStep;
                double prod = kv(h) * Math.max(0.0, Math.cos(Math.toRadians(thetaDeg(h))));
                if (Double.isFinite(prod) && prod > maxProd) maxProd = prod;
            }
            this.maxKvCosTheta = maxProd;

            double minD = Double.NaN;
            double maxD = Double.NaN;
            double[] tmp = new double[4];
            for (int i = 0; i < nd; i++) {
                double d = dMin + i * dStep;
                if (hasAnyValidStationaryHood(d, tmp)) {
                    if (Double.isNaN(minD)) minD = d;
                    maxD = d;
                }
            }
            this.minStatDistIn = Double.isNaN(minD) ? dMin : minD;
            this.maxStatDistIn = Double.isNaN(maxD) ? dMax : maxD;
        }

        double kv(double hood) {
            return BucketShotSolver.kv(hood, kvMax, dkv, hTau);
        }

        double thetaDeg(double hood) {
            return BucketShotSolver.thetaDeg(hood, theta0Deg, thetaSlopeDeg);
        }

        boolean matches(double h, double diam, double cdVal, double lz,
                        double kvMaxVal, double dkvVal, double hTauVal,
                        double theta0Val, double thetaSlopeVal) {
            return Double.compare(this.bucketHeightIn, h) == 0
                    && Double.compare(this.bucketDiameterIn, diam) == 0
                    && Double.compare(this.cd, cdVal) == 0
                    && Double.compare(this.launchZIn, lz) == 0
                    && Double.compare(this.kvMax, kvMaxVal) == 0
                    && Double.compare(this.dkv, dkvVal) == 0
                    && Double.compare(this.hTau, hTauVal) == 0
                    && Double.compare(this.theta0Deg, theta0Val) == 0
                    && Double.compare(this.thetaSlopeDeg, thetaSlopeVal) == 0;
        }

        int idx(int i, int j, int k) {
            return (i * nv + j) * nh + k;
        }

        private boolean hasAnyValidStationaryHood(double d, double[] tmp) {
            for (int k = 0; k < nh; k++) {
                double h = hMin + k * hStep;
                if (trilinear(d, 0.0, h, tmp)) return true;
            }
            return false;
        }

        double lookupHoodOpt(double d) {
            if (d <= dMin) return hoodOpt[0];
            if (d >= dMax) return hoodOpt[nd - 1];
            double u = (d - dMin) / dStep;
            int i0 = Math.min(nd - 2, Math.max(0, (int) Math.floor(u)));
            double f = u - i0;
            return hoodOpt[i0] + f * (hoodOpt[i0 + 1] - hoodOpt[i0]);
        }

        boolean trilinear(double d, double vRad, double hood, double[] out4) {
            if (!Double.isFinite(d) || !Double.isFinite(vRad) || !Double.isFinite(hood)) {
                return false;
            }
            if (d < dMin || d > dMax || vRad < vMin || vRad > vMax || hood < hMin - 1e-9 || hood > hMax + 1e-9) {
                return false;
            }
            double hc = Math.max(hMin, Math.min(hMax, hood));
            double ud = (d - dMin) / dStep;
            double uv = (vRad - vMin) / vStep;
            double uh = (hc - hMin) / hStep;

            int i0 = Math.min(nd - 2, Math.max(0, (int) Math.floor(ud)));
            int j0 = Math.min(nv - 2, Math.max(0, (int) Math.floor(uv)));
            int k0 = Math.min(nh - 2, Math.max(0, (int) Math.floor(uh)));

            double fd = ud - i0;
            double fv = uv - j0;
            double fh = uh - k0;

            double rMin = 0.0;
            double rMax = 0.0;
            double tVal = 0.0;
            double eVal = 0.0;
            double wSum = 0.0;

            for (int di = 0; di <= 1; di++) {
                double wd = di == 0 ? (1.0 - fd) : fd;
                if (wd <= CORNER_WEIGHT_EPS) continue;
                for (int dj = 0; dj <= 1; dj++) {
                    double wdv = wd * (dj == 0 ? (1.0 - fv) : fv);
                    if (wdv <= CORNER_WEIGHT_EPS) continue;
                    for (int dk = 0; dk <= 1; dk++) {
                        double fhW = dk == 0 ? (1.0 - fh) : fh;
                        if (fhW <= CORNER_WEIGHT_EPS) continue;
                        int id = idx(i0 + di, j0 + dj, k0 + dk);
                        float a = rpmMin[id];
                        float b = rpmMax[id];
                        float c = tof[id];
                        float e = entryDeg[id];
                        if (!Float.isFinite(a) || !Float.isFinite(b) || !Float.isFinite(c) || !Float.isFinite(e)) {
                            return false;
                        }
                        double kvCorner = kv(hMin + (k0 + dk) * hStep);
                        double w = wdv * fhW;
                        rMin += w * (a * kvCorner);
                        rMax += w * (b * kvCorner);
                        tVal += w * c;
                        eVal += w * e;
                        wSum += w;
                    }
                }
            }
            if (wSum <= 0.0) return false;
            double invKvQ = 1.0 / (kv(hc) * wSum);
            out4[0] = rMin * invKvQ;
            out4[1] = rMax * invKvQ;
            out4[2] = tVal / wSum;
            out4[3] = eVal / wSum;
            return true;
        }
    }

    private static volatile TableData cachedTable;

    public static double kv(double hood) {
        return kv(hood, KV_MAX, DKV, H_TAU);
    }

    public static double kv(double hood, double kvMax, double dkv, double hTau) {
        if (dkv == 0.0) return kvMax;
        return kvMax - dkv * Math.exp(-hood / hTau);
    }

    public static double thetaDeg(double hood) {
        return thetaDeg(hood, THETA0_DEG, THETA_SLOPE_DEG);
    }

    public static double thetaDeg(double hood, double theta0Deg, double thetaSlopeDeg) {
        return theta0Deg + thetaSlopeDeg * hood;
    }

    public static double effectiveRadiusIn(double bucketDiameterIn) {
        double d = Double.isFinite(bucketDiameterIn) ? bucketDiameterIn : DEFAULT_BUCKET_DIAMETER_IN;
        return Math.max(1.5, 0.5 * d - BALL_RADIUS_IN);
    }

    private static double sanitize(double v, double fallback, double lo, double hi) {
        if (!Double.isFinite(v)) return fallback;
        return Math.max(lo, Math.min(hi, v));
    }

    /** Ensures the cached table matches the given parameters (using default aero constants), rebuilding if needed. */
    public static TableData ensureBuilt(double bucketHeightIn, double bucketDiameterIn, double cd, double launchZIn) {
        return ensureBuilt(bucketHeightIn, bucketDiameterIn, cd, launchZIn,
                KV_MAX, DKV, H_TAU, THETA0_DEG, THETA_SLOPE_DEG);
    }

    /** Ensures the cached table matches the given bucket and M7 aero parameters, rebuilding if needed. */
    public static TableData ensureBuilt(double bucketHeightIn, double bucketDiameterIn, double cd, double launchZIn,
                                        double kvMax, double dkv, double hTau,
                                        double theta0Deg, double thetaSlopeDeg) {
        double h = sanitize(bucketHeightIn, DEFAULT_BUCKET_HEIGHT_IN, 0.0, 120.0);
        double diam = sanitize(bucketDiameterIn, DEFAULT_BUCKET_DIAMETER_IN, 3.0, 60.0);
        double cdVal = sanitize(cd, DEFAULT_CD, 0.0, 0.25);
        double lz = sanitize(launchZIn, DEFAULT_LAUNCH_Z_IN, 0.0, 60.0);
        double kvMaxVal = sanitize(kvMax, KV_MAX, 0.01, 1.0);
        double dkvVal = sanitize(dkv, DKV, -0.5, 0.5);
        double hTauVal = sanitize(hTau, H_TAU, 1e-4, 1e4);
        double th0Val = sanitize(theta0Deg, THETA0_DEG, 10.0, 89.5);
        double thSlopeVal = sanitize(thetaSlopeDeg, THETA_SLOPE_DEG, -80.0, 80.0);

        TableData t = cachedTable;
        if (t != null && t.matches(h, diam, cdVal, lz, kvMaxVal, dkvVal, hTauVal, th0Val, thSlopeVal)) {
            return t;
        }
        synchronized (BucketShotSolver.class) {
            t = cachedTable;
            if (t != null && t.matches(h, diam, cdVal, lz, kvMaxVal, dkvVal, hTauVal, th0Val, thSlopeVal)) {
                return t;
            }
            t = buildTable(h, diam, cdVal, lz, kvMaxVal, dkvVal, hTauVal, th0Val, thSlopeVal);
            cachedTable = t;
            return t;
        }
    }

    private static TableData getDefaultTable() {
        TableData t = cachedTable;
        if (t != null) return t;
        return ensureBuilt(DEFAULT_BUCKET_HEIGHT_IN, DEFAULT_BUCKET_DIAMETER_IN, DEFAULT_CD, DEFAULT_LAUNCH_Z_IN);
    }

    public static long lastBuildMs() {
        TableData t = cachedTable;
        return t != null ? t.buildTimeMs : -1L;
    }

    public static double minStationaryDistIn() {
        return getDefaultTable().minStatDistIn;
    }

    public static double maxStationaryDistIn() {
        return getDefaultTable().maxStatDistIn;
    }

    public static double hoodOpt(double distIn) {
        return getDefaultTable().lookupHoodOpt(distIn);
    }

    /** Convenience allocating solve using active/default config. */
    public static Result solveMoving(double distIn, double vRadInS, double vTanInS,
                                     double aimBias, double hoodBias, boolean leadEnabled) {
        Result r = new Result();
        solveMoving(distIn, vRadInS, vTanInS, aimBias, hoodBias, leadEnabled, r);
        return r;
    }

    /** Zero-allocation solve using the currently cached (or default) bucket configuration. */
    public static boolean solveMoving(double distIn, double vRadInS, double vTanInS,
                                      double aimBias, double hoodBias, boolean leadEnabled, Result out) {
        TableData tbl = getDefaultTable();
        return solveWithTable(tbl, distIn, vRadInS, vTanInS, aimBias, hoodBias, leadEnabled, out);
    }

    /** Zero-allocation solve for explicit bucket parameters (default M7 aero constants; lazily rebuilds on change). */
    public static boolean solveInto(double bucketHeightIn, double bucketDiameterIn, double cd, double launchZIn,
                                    double distIn, double vRadInS, double vTanInS,
                                    double aimBias, double hoodBias, boolean leadEnabled, Result out) {
        return solveInto(bucketHeightIn, bucketDiameterIn, cd, launchZIn,
                KV_MAX, DKV, H_TAU, THETA0_DEG, THETA_SLOPE_DEG,
                distIn, vRadInS, vTanInS, aimBias, hoodBias, leadEnabled, out);
    }

    /** Zero-allocation solve for explicit bucket and M7 aero parameters (lazily rebuilds only when parameters change). */
    public static boolean solveInto(double bucketHeightIn, double bucketDiameterIn, double cd, double launchZIn,
                                    double kvMax, double dkv, double hTau, double theta0Deg, double thetaSlopeDeg,
                                    double distIn, double vRadInS, double vTanInS,
                                    double aimBias, double hoodBias, boolean leadEnabled, Result out) {
        TableData tbl = ensureBuilt(bucketHeightIn, bucketDiameterIn, cd, launchZIn,
                kvMax, dkv, hTau, theta0Deg, thetaSlopeDeg);
        return solveWithTable(tbl, distIn, vRadInS, vTanInS, aimBias, hoodBias, leadEnabled, out);
    }

    private static boolean solveWithTable(TableData tbl, double distIn, double vRadInS, double vTanInS,
                                          double aimBias, double hoodBias, boolean leadEnabled, Result out) {
        if (tbl == null) {
            out.fail("NO_TABLE", distIn, vRadInS, vTanInS);
            return false;
        }
        if (!Double.isFinite(distIn)) {
            out.fail("OOB_DIST", distIn, vRadInS, vTanInS);
            return false;
        }
        double bias = clampAimBias(aimBias);
        double[] buf = out.buf;

        boolean stationary = !leadEnabled
                || (Double.isFinite(vRadInS) && Double.isFinite(vTanInS)
                && Math.hypot(vRadInS, vTanInS) < STILL_SPEED_IN_S);
        if (stationary) {
            double dQuery = Math.max(tbl.minStatDistIn, Math.min(tbl.maxStatDistIn, distIn));
            double targetHood = computeTargetHood(tbl, dQuery, hoodBias, buf);
            if (!tbl.trilinear(dQuery, 0.0, targetHood, buf)) {
                out.fail("NO_VALID_CELL", dQuery, 0.0, 0.0);
                return false;
            }
            fillValidResult(tbl, dQuery, 0.0, 0.0, 0.0, targetHood, bias, 0.0, buf, out);
            return true;
        }

        if (distIn < tbl.dMin || distIn > tbl.dMax) {
            out.fail("OOB_DIST", distIn, vRadInS, vTanInS);
            return false;
        }
        if (!Double.isFinite(vRadInS) || !Double.isFinite(vTanInS)) {
            out.fail("OOB_VRAD", distIn, vRadInS, vTanInS);
            return false;
        }
        double maxPossibleH = tbl.maxKvCosTheta * MAX_RPM;
        if (Math.abs(vTanInS) > MAX_TAN_RATIO * maxPossibleH) {
            out.fail("TAN_EXCEEDS_H", distIn, vRadInS, vTanInS);
            return false;
        }

        double hoodTarget = computeTargetHood(tbl, distIn, hoodBias, buf);
        String primaryReason = trySolveHood3D(tbl, distIn, vRadInS, vTanInS, hoodTarget, bias, out);
        if (primaryReason == null) {
            return true;
        }

        boolean sawTan = "TAN_EXCEEDS_H".equals(primaryReason);
        boolean sawOobVrad = "OOB_VRAD".equals(primaryReason);
        boolean sawNoConv = "NO_CONVERGE".equals(primaryReason);

        double hBase = Math.round(hoodTarget * 100.0) / 100.0;
        double maxSpan = Math.max(tbl.hMax - hBase, hBase - tbl.hMin) + FALLBACK_HOOD_STEP;
        for (double delta = 0.0; delta <= maxSpan + 1e-9; delta += FALLBACK_HOOD_STEP) {
            double hFlat = hBase + delta;
            if (hFlat >= tbl.hMin - 1e-9 && hFlat <= tbl.hMax + 1e-9) {
                double hc = Math.max(tbl.hMin, Math.min(tbl.hMax, hFlat));
                String reason = trySolveHood3D(tbl, distIn, vRadInS, vTanInS, hc, bias, out);
                if (reason == null) return true;
                if ("TAN_EXCEEDS_H".equals(reason)) sawTan = true;
                else if ("OOB_VRAD".equals(reason)) sawOobVrad = true;
                else if ("NO_CONVERGE".equals(reason)) sawNoConv = true;
            }
            if (delta > 0.0) {
                double hSteep = hBase - delta;
                if (hSteep >= tbl.hMin - 1e-9 && hSteep <= tbl.hMax + 1e-9) {
                    double hc = Math.max(tbl.hMin, Math.min(tbl.hMax, hSteep));
                    String reason = trySolveHood3D(tbl, distIn, vRadInS, vTanInS, hc, bias, out);
                    if (reason == null) return true;
                    if ("TAN_EXCEEDS_H".equals(reason)) sawTan = true;
                    else if ("OOB_VRAD".equals(reason)) sawOobVrad = true;
                    else if ("NO_CONVERGE".equals(reason)) sawNoConv = true;
                }
            }
        }

        String finalReason;
        if ("TAN_EXCEEDS_H".equals(primaryReason) || "OOB_VRAD".equals(primaryReason)
                || "NO_CONVERGE".equals(primaryReason)) {
            finalReason = primaryReason;
        } else if (sawOobVrad) {
            finalReason = "OOB_VRAD";
        } else if (sawTan) {
            finalReason = "TAN_EXCEEDS_H";
        } else if (sawNoConv) {
            finalReason = "NO_CONVERGE";
        } else {
            finalReason = "NO_VALID_CELL";
        }
        out.fail(finalReason, distIn, vRadInS, vTanInS);
        return false;
    }

    private static String trySolveHood3D(TableData tbl, double d, double vRad, double vTan,
                                         double hood, double bias, Result out) {
        double[] buf = out.buf;
        double kv = tbl.kv(hood);
        double cosTh = Math.cos(Math.toRadians(tbl.thetaDeg(hood)));
        if (cosTh <= 1e-6) return "NO_VALID_CELL";

        double vRadEff = vRad;
        if (Math.abs(vTan) > 1e-6 && tbl.trilinear(d, 0.0, hood, buf)) {
            double rMid = 0.5 * (buf[0] + buf[1]);
            double rTol = 0.5 * (buf[1] - buf[0]);
            double rpmSeed = Math.max(buf[0], Math.min(buf[1], rMid + bias * rTol));
            double hSeed = kv * rpmSeed * cosTh;
            if (Math.abs(vTan) < hSeed) {
                vRadEff = vRad + Math.sqrt(hSeed * hSeed - vTan * vTan) - hSeed;
            }
        }

        double prevRpm = Double.NaN;
        double rpm;
        double leadRad = 0.0;
        boolean converged = false;

        for (int it = 0; it < MAX_SOLVE_ITERS; it++) {
            if (vRadEff < tbl.vMin || vRadEff > tbl.vMax) {
                return "OOB_VRAD";
            }
            if (!tbl.trilinear(d, vRadEff, hood, buf)) {
                return "NO_VALID_CELL";
            }
            double rpmMid = 0.5 * (buf[0] + buf[1]);
            double tol = 0.5 * (buf[1] - buf[0]);
            rpm = Math.max(buf[0], Math.min(buf[1], rpmMid + bias * tol));

            double hSpeed = kv * rpm * cosTh;
            if (hSpeed <= 1e-6 || Math.abs(vTan) > MAX_TAN_RATIO * hSpeed) {
                return "TAN_EXCEEDS_H";
            }

            leadRad = Math.asin(-vTan / hSpeed);
            double vRadEffNext = vRad + Math.sqrt(hSpeed * hSpeed - vTan * vTan) - hSpeed;

            if (it >= 1 && Double.isFinite(prevRpm) && Math.abs(rpm - prevRpm) < CONVERGE_RPM_TOL) {
                vRadEff = vRadEffNext;
                converged = true;
                break;
            }
            prevRpm = rpm;
            vRadEff = vRadEffNext;
        }

        if (!converged) {
            return "NO_CONVERGE";
        }

        if (vRadEff < tbl.vMin || vRadEff > tbl.vMax) {
            return "OOB_VRAD";
        }
        if (!tbl.trilinear(d, vRadEff, hood, buf)) {
            return "NO_VALID_CELL";
        }
        double rpmMid = 0.5 * (buf[0] + buf[1]);
        double tol = 0.5 * (buf[1] - buf[0]);
        rpm = Math.max(buf[0], Math.min(buf[1], rpmMid + bias * tol));
        double hSpeed = kv * rpm * cosTh;
        if (hSpeed <= 1e-6 || Math.abs(vTan) > MAX_TAN_RATIO * hSpeed) {
            return "TAN_EXCEEDS_H";
        }
        leadRad = Math.asin(-vTan / hSpeed);
        double vRadEffFinal = vRad + Math.sqrt(hSpeed * hSpeed - vTan * vTan) - hSpeed;
        if (vRadEffFinal < tbl.vMin || vRadEffFinal > tbl.vMax) {
            return "OOB_VRAD";
        }
        if (!tbl.trilinear(d, vRadEffFinal, hood, buf)) {
            return "NO_VALID_CELL";
        }

        fillValidResult(tbl, d, vRad, vTan, vRadEffFinal, hood, bias, leadRad, buf, out);
        return null;
    }

    private static double computeTargetHood(TableData tbl, double d, double hoodBias, double[] tmp) {
        double hOpt = tbl.lookupHoodOpt(d);
        double bias = clampHoodBias(hoodBias);

        double hValidMin = Double.NaN;
        double hValidMax = Double.NaN;
        for (int k = 0; k < tbl.nh; k++) {
            double h = tbl.hMin + k * tbl.hStep;
            if (tbl.trilinear(d, 0.0, h, tmp)) {
                if (Double.isNaN(hValidMin)) hValidMin = h;
                hValidMax = h;
            }
        }
        if (Double.isNaN(hValidMin)) {
            return hOpt;
        }
        double hCenter = Math.max(hValidMin, Math.min(hValidMax, hOpt));
        if (Math.abs(bias) <= 1e-9) {
            return tbl.trilinear(d, 0.0, hOpt, tmp) ? hOpt : hCenter;
        }
        if (bias >= 1.0 - 1e-9) return hValidMax;
        if (bias <= -1.0 + 1e-9) return hValidMin;
        double h = bias > 0.0
                ? hCenter + bias * (hValidMax - hCenter)
                : hCenter + bias * (hCenter - hValidMin);
        return Math.max(hValidMin, Math.min(hValidMax, h));
    }

    private static void fillValidResult(TableData tbl, double d, double vRad, double vTan,
                                        double vRadEff, double hood, double bias,
                                        double leadRad, double[] interp, Result out) {
        double rpmMin = interp[0];
        double rpmMax = interp[1];
        double rpmMid = 0.5 * (rpmMin + rpmMax);
        double tol = 0.5 * (rpmMax - rpmMin);
        double rpm = Math.max(rpmMin, Math.min(rpmMax, rpmMid + bias * tol));
        double cosTh = Math.cos(Math.toRadians(tbl.thetaDeg(hood)));
        double hSpeed = tbl.kv(hood) * rpm * cosTh;

        out.valid = true;
        out.blockReason = null;
        out.distIn = d;
        out.vRadInS = vRad;
        out.vTanInS = vTan;
        out.vRadEffInS = vRadEff;
        out.hood = hood;
        out.rpm = rpm;
        out.rpmMin = rpmMin;
        out.rpmMid = rpmMid;
        out.rpmMax = rpmMax;
        out.rpmTol = tol;
        out.tofSec = interp[2];
        out.entryDeg = interp[3];
        out.leadYawDeg = Math.toDegrees(leadRad);
        out.horizSpeedInS = hSpeed;
    }

    private static double clampAimBias(double aimBias) {
        if (!Double.isFinite(aimBias)) return 0.0;
        return Math.max(-MAX_AIM_BIAS, Math.min(MAX_AIM_BIAS, aimBias));
    }

    private static double clampHoodBias(double hoodBias) {
        if (!Double.isFinite(hoodBias)) return 0.0;
        return Math.max(-1.0, Math.min(1.0, hoodBias));
    }

    // ------------------------------------------------------------------ Table builder (RK4 dt=0.050 + Hermite)

    private static double hermiteVal(double y0, double m0, double y1, double m1, double tau) {
        double t2 = tau * tau;
        double t3 = t2 * tau;
        return (2.0 * t3 - 3.0 * t2 + 1.0) * y0
                + (t3 - 2.0 * t2 + tau) * m0
                + (-2.0 * t3 + 3.0 * t2) * y1
                + (t3 - t2) * m1;
    }

    private static double hermiteDeriv(double y0, double m0, double y1, double m1, double tau) {
        double t2 = tau * tau;
        return (6.0 * t2 - 6.0 * tau) * y0
                + (3.0 * t2 - 4.0 * tau + 1.0) * m0
                + (-6.0 * t2 + 6.0 * tau) * y1
                + (3.0 * t2 - 2.0 * tau) * m1;
    }

    private static double solveHermiteRoot(double f0, double m0, double f1, double m1) {
        double lo = 0.0;
        double hi = 1.0;
        double tau = f0 / (f0 - f1);
        if (!Double.isFinite(tau) || tau <= 0.0 || tau >= 1.0) tau = 0.5;
        for (int it = 0; it < 10; it++) {
            double val = hermiteVal(f0, m0, f1, m1, tau);
            if (Math.abs(val) < 1e-12) break;
            if (val > 0.0) lo = tau;
            else hi = tau;
            double df = hermiteDeriv(f0, m0, f1, m1, tau);
            double next = Math.abs(df) > 1e-12 ? (tau - val / df) : 0.5 * (lo + hi);
            if (next <= lo || next >= hi) next = 0.5 * (lo + hi);
            tau = next;
        }
        return tau;
    }

    /** Simulates 2D ball flight with RK4 (dt = 0.050 s) until descending crossing of z = bucketHeightIn. */
    private static boolean simulate2D(double vRadInS, double kv, double cosTh, double sinTh, double rpm,
                                      double cd, double launchZIn, double bucketHeightIn, double[] out3) {
        double v0 = kv * rpm * IN_TO_M;
        double vx = v0 * cosTh + vRadInS * IN_TO_M;
        double vz = v0 * sinTh;
        double x = 0.0;
        double z = launchZIn * IN_TO_M;
        double zTarget = bucketHeightIn * IN_TO_M;
        double dt = RK4_DT_SEC;
        double t = 0.0;

        int maxSteps = (int) Math.ceil(MAX_FLIGHT_TIME_S / dt);
        for (int step = 0; step < maxSteps; step++) {
            double sp0 = Math.hypot(vx, vz);
            double ax0 = -cd * sp0 * vx;
            double az0 = -G_MPS2 - cd * sp0 * vz;

            double vx1 = vx + 0.5 * dt * ax0;
            double vz1 = vz + 0.5 * dt * az0;
            double sp1 = Math.hypot(vx1, vz1);
            double ax1 = -cd * sp1 * vx1;
            double az1 = -G_MPS2 - cd * sp1 * vz1;

            double vx2 = vx + 0.5 * dt * ax1;
            double vz2 = vz + 0.5 * dt * az1;
            double sp2 = Math.hypot(vx2, vz2);
            double ax2 = -cd * sp2 * vx2;
            double az2 = -G_MPS2 - cd * sp2 * vz2;

            double vx3 = vx + dt * ax2;
            double vz3 = vz + dt * az2;
            double sp3 = Math.hypot(vx3, vz3);
            double ax3 = -cd * sp3 * vx3;
            double az3 = -G_MPS2 - cd * sp3 * vz3;

            double nx = x + (dt / 6.0) * (vx + 2.0 * vx1 + 2.0 * vx2 + vx3);
            double nz = z + (dt / 6.0) * (vz + 2.0 * vz1 + 2.0 * vz2 + vz3);
            double nvx = vx + (dt / 6.0) * (ax0 + 2.0 * ax1 + 2.0 * ax2 + ax3);
            double nvz = vz + (dt / 6.0) * (az0 + 2.0 * az1 + 2.0 * az2 + az3);

            double f0 = z - zTarget;
            double f1 = nz - zTarget;
            if (f0 > 0.0 && f1 <= 0.0) {
                double nsp = Math.hypot(nvx, nvz);
                double nax = -cd * nsp * nvx;
                double naz = -G_MPS2 - cd * nsp * nvz;

                double tau = solveHermiteRoot(f0, vz * dt, f1, nvz * dt);
                double xc = hermiteVal(x, vx * dt, nx, nvx * dt, tau);
                double vxc = hermiteVal(vx, ax0 * dt, nvx, nax * dt, tau);
                double vzc = hermiteVal(vz, az0 * dt, nvz, naz * dt, tau);

                if (xc > 0.0 && vxc > 0.0 && vzc < 0.0) {
                    out3[0] = xc * M_TO_IN;
                    out3[1] = t + tau * dt;
                    out3[2] = Math.toDegrees(Math.atan2(vzc, vxc));
                    return true;
                }
            }

            x = nx;
            z = nz;
            vx = nvx;
            vz = nvz;
            t += dt;

            if (z < zTarget && vz < 0.0) break;
        }
        return false;
    }

    private static double solveRpmForX(double vRadInS, double kv, double cosTh, double sinTh,
                                       double targetXIn, double rLo, double xLo, double rHi, double xHi,
                                       double cd, double launchZIn, double bucketHeightIn,
                                       double[] simBuf, double[] entryOut) {
        double lo = rLo;
        double fl = xLo - targetXIn;
        double hi = rHi;
        double fh = xHi - targetXIn;
        if (fl > 0.0 || fh < 0.0) return Double.NaN;

        double lastEntry = Double.NaN;
        for (int it = 0; it < 12; it++) {
            double mid = (it < 5 && Math.abs(fh - fl) > 1e-9)
                    ? lo - fl * (hi - lo) / (fh - fl)
                    : 0.5 * (lo + hi);
            if (mid <= lo || mid >= hi) mid = 0.5 * (lo + hi);
            if (!simulate2D(vRadInS, kv, cosTh, sinTh, mid, cd, launchZIn, bucketHeightIn, simBuf)) {
                lo = mid;
                fl = -targetXIn;
                continue;
            }
            lastEntry = simBuf[2];
            double f = simBuf[0] - targetXIn;
            if (Math.abs(f) < 0.01) {
                entryOut[0] = lastEntry;
                return mid;
            }
            if (f >= 0.0) {
                hi = mid;
                fh = f;
            } else {
                lo = mid;
                fl = f;
            }
        }
        double res = 0.5 * (lo + hi);
        if (simulate2D(vRadInS, kv, cosTh, sinTh, res, cd, launchZIn, bucketHeightIn, simBuf)) {
            entryOut[0] = simBuf[2];
        } else {
            entryOut[0] = lastEntry;
        }
        return res;
    }

    private static TableData buildTable(double bucketHeightIn, double bucketDiameterIn, double cd, double launchZIn,
                                        double kvMax, double dkv, double hTau,
                                        double theta0Deg, double thetaSlopeDeg) {
        long t0Ns = System.nanoTime();
        double rEff = effectiveRadiusIn(bucketDiameterIn);

        int total = ND * NV * NH;
        float[] rpmMin = new float[total];
        float[] rpmMax = new float[total];
        float[] tof = new float[total];
        float[] entryDeg = new float[total];
        Arrays.fill(rpmMin, Float.NaN);
        Arrays.fill(rpmMax, Float.NaN);
        Arrays.fill(tof, Float.NaN);
        Arrays.fill(entryDeg, Float.NaN);

        int nSweep = (int) Math.round((MAX_RPM - MIN_RPM) / COARSE_RPM_STEP) + 1;
        double[] swRpm = new double[nSweep];
        double[] swX = new double[nSweep];
        boolean[] swOk = new boolean[nSweep];
        double[] simBuf = new double[3];
        double[] eOut = new double[1];

        for (int k = 0; k < NH; k++) {
            double h = H_MIN + k * H_STEP;
            double kv = kv(h, kvMax, dkv, hTau);
            double th = Math.toRadians(thetaDeg(h, theta0Deg, thetaSlopeDeg));
            double cosTh = Math.cos(th);
            double sinTh = Math.sin(th);
            for (int j = 0; j < NV; j++) {
                double vRad = V_MIN_IN_S + j * V_STEP_IN_S;
                for (int s = 0; s < nSweep; s++) {
                    double r = (s == nSweep - 1) ? MAX_RPM : (MIN_RPM + s * COARSE_RPM_STEP);
                    swRpm[s] = r;
                    swOk[s] = simulate2D(vRad, kv, cosTh, sinTh, r, cd, launchZIn, bucketHeightIn, simBuf);
                    swX[s] = swOk[s] ? simBuf[0] : -1e9;
                }
                for (int i = 0; i < ND; i++) {
                    double d = D_MIN_IN + i * D_STEP_IN;
                    double loT = d - rEff;
                    double hiT = d + rEff;
                    if (swOk[0] && swX[0] > loT) continue;
                    int sLo = -1;
                    int sHi = -1;
                    for (int s = 1; s < nSweep; s++) {
                        boolean pA = swOk[s - 1] && swX[s - 1] >= loT;
                        boolean cA = swOk[s] && swX[s] >= loT;
                        if (sLo < 0 && !pA && cA) sLo = s - 1;
                        boolean pB = swOk[s - 1] && swX[s - 1] >= hiT;
                        boolean cB = swOk[s] && swX[s] >= hiT;
                        if (sHi < 0 && !pB && cB) {
                            sHi = s - 1;
                            break;
                        }
                    }
                    if (sLo < 0 || sHi < 0) continue;

                    double rMin = solveRpmForX(vRad, kv, cosTh, sinTh, loT,
                            swRpm[sLo], swX[sLo], swRpm[sLo + 1], swX[sLo + 1],
                            cd, launchZIn, bucketHeightIn, simBuf, eOut);
                    double eMin = eOut[0];
                    if (!Double.isFinite(rMin) || !Double.isFinite(eMin) || eMin > MAX_ENTRY_DEG || eMin < MIN_ENTRY_DEG) {
                        continue;
                    }

                    double rMax = solveRpmForX(vRad, kv, cosTh, sinTh, hiT,
                            swRpm[sHi], swX[sHi], swRpm[sHi + 1], swX[sHi + 1],
                            cd, launchZIn, bucketHeightIn, simBuf, eOut);
                    double eMax = eOut[0];
                    if (!Double.isFinite(rMax) || !Double.isFinite(eMax) || eMax > MAX_ENTRY_DEG || eMax < MIN_ENTRY_DEG) {
                        continue;
                    }

                    if (!(rMin >= MIN_RPM && rMax <= MAX_RPM && rMin < rMax)) continue;
                    double rMid = 0.5 * (rMin + rMax);
                    if (!simulate2D(vRad, kv, cosTh, sinTh, rMid, cd, launchZIn, bucketHeightIn, simBuf)) continue;
                    if (simBuf[2] > MAX_ENTRY_DEG || simBuf[2] < MIN_ENTRY_DEG) continue;

                    int id = (i * NV + j) * NH + k;
                    rpmMin[id] = (float) rMin;
                    rpmMax[id] = (float) rMax;
                    tof[id] = (float) simBuf[1];
                    entryDeg[id] = (float) simBuf[2];
                }
            }
        }

        float[] hoodOpt = new float[ND];
        TableData tbl = new TableData(bucketHeightIn, bucketDiameterIn, cd, launchZIn,
                kvMax, dkv, hTau, theta0Deg, thetaSlopeDeg,
                hoodOpt, rpmMin, rpmMax, tof, entryDeg, 0L);
        computeHoodOpt(tbl, rEff, cd, launchZIn, bucketHeightIn, swRpm, swX, swOk, simBuf, eOut);
        long buildMs = Math.max(0L, (System.nanoTime() - t0Ns) / 1_000_000L);
        return new TableData(bucketHeightIn, bucketDiameterIn, cd, launchZIn,
                kvMax, dkv, hTau, theta0Deg, thetaSlopeDeg,
                hoodOpt, rpmMin, rpmMax, tof, entryDeg, buildMs);
    }

    private static void computeHoodOpt(TableData tbl, double rEff, double cd, double launchZIn, double bucketHeightIn,
                                       double[] swRpm, double[] swX, boolean[] swOk,
                                       double[] simBuf, double[] eOut) {
        int nHoodScan = (int) Math.round((H_MAX - H_MIN) / HOOD_OPT_SCAN_STEP) + 1;
        double[] raw = new double[ND];
        boolean[] hasValid = new boolean[ND];
        boolean[] hasOptValid = new boolean[ND];
        double[] bestScore = new double[ND];
        double[] fbRaw = new double[ND];
        boolean[] fbValid = new boolean[ND];
        double[] fbScore = new double[ND];
        Arrays.fill(bestScore, -1.0);
        Arrays.fill(fbScore, -1.0);
        Arrays.fill(raw, OPT_HOOD_MIN);

        int nSweep = swRpm.length;
        double[] probe = new double[4];

        for (int m = 0; m < nHoodScan; m++) {
            double h = (m == nHoodScan - 1) ? H_MAX : (H_MIN + m * HOOD_OPT_SCAN_STEP);
            double kv = tbl.kv(h);
            double thDeg = tbl.thetaDeg(h);
            double th = Math.toRadians(thDeg);
            double cosTh = Math.cos(th);
            double sinTh = Math.sin(th);
            double thPlus = Math.toRadians(thDeg + 0.5);
            double cosThP = Math.cos(thPlus);
            double sinThP = Math.sin(thPlus);
            double thMinus = Math.toRadians(thDeg - 0.5);
            double cosThM = Math.cos(thMinus);
            double sinThM = Math.sin(thMinus);
            boolean inOptBand = h >= OPT_HOOD_MIN - 1e-9;

            for (int s = 0; s < nSweep; s++) {
                double r = (s == nSweep - 1) ? MAX_RPM : (MIN_RPM + s * COARSE_RPM_STEP);
                swRpm[s] = r;
                swOk[s] = simulate2D(0.0, kv, cosTh, sinTh, r, cd, launchZIn, bucketHeightIn, simBuf);
                swX[s] = swOk[s] ? simBuf[0] : -1e9;
            }
            for (int i = 0; i < ND; i++) {
                double d = D_MIN_IN + i * D_STEP_IN;
                if (!tbl.trilinear(d, 0.0, h, probe)) continue;
                double loT = d - rEff;
                double hiT = d + rEff;
                if (swOk[0] && swX[0] > loT) continue;
                int sLo = -1;
                int sHi = -1;
                for (int s = 1; s < nSweep; s++) {
                    boolean pA = swOk[s - 1] && swX[s - 1] >= loT;
                    boolean cA = swOk[s] && swX[s] >= loT;
                    if (sLo < 0 && !pA && cA) sLo = s - 1;
                    boolean pB = swOk[s - 1] && swX[s - 1] >= hiT;
                    boolean cB = swOk[s] && swX[s] >= hiT;
                    if (sHi < 0 && !pB && cB) {
                        sHi = s - 1;
                        break;
                    }
                }
                if (sLo < 0 || sHi < 0) continue;

                double rMin = solveRpmForX(0.0, kv, cosTh, sinTh, loT,
                        swRpm[sLo], swX[sLo], swRpm[sLo + 1], swX[sLo + 1],
                        cd, launchZIn, bucketHeightIn, simBuf, eOut);
                if (!Double.isFinite(rMin) || eOut[0] > MAX_ENTRY_DEG || eOut[0] < MIN_ENTRY_DEG) continue;
                double rMax = solveRpmForX(0.0, kv, cosTh, sinTh, hiT,
                        swRpm[sHi], swX[sHi], swRpm[sHi + 1], swX[sHi + 1],
                        cd, launchZIn, bucketHeightIn, simBuf, eOut);
                if (!Double.isFinite(rMax) || eOut[0] > MAX_ENTRY_DEG || eOut[0] < MIN_ENTRY_DEG) continue;
                if (!(rMin >= MIN_RPM && rMax <= MAX_RPM && rMin < rMax)) continue;

                double rMid = 0.5 * (rMin + rMax);
                if (!simulate2D(0.0, kv, cosTh, sinTh, rMid, cd, launchZIn, bucketHeightIn, simBuf)) continue;
                if (simBuf[2] > MAX_ENTRY_DEG || simBuf[2] < MIN_ENTRY_DEG) continue;

                double tol = 0.5 * (rMax - rMin);
                double dRdTh = 0.0;
                if (simulate2D(0.0, kv, cosThP, sinThP, rMid, cd, launchZIn, bucketHeightIn, simBuf)) {
                    double xP = simBuf[0];
                    if (simulate2D(0.0, kv, cosThM, sinThM, rMid, cd, launchZIn, bucketHeightIn, simBuf)) {
                        dRdTh = Math.abs(xP - simBuf[0]);
                    }
                }
                double sigR = Math.hypot((rEff / tol) * OPT_SIGMA_RPM, dRdTh * OPT_SIGMA_THETA_DEG);
                double score = sigR > 1e-9 ? (rEff / sigR) : tol;
                if (inOptBand) {
                    if (score > bestScore[i]) {
                        bestScore[i] = score;
                        raw[i] = h;
                        hasOptValid[i] = true;
                    }
                } else if (score > fbScore[i]) {
                    fbScore[i] = score;
                    fbRaw[i] = h;
                    fbValid[i] = true;
                }
            }
        }

        for (int i = 0; i < ND; i++) {
            if (hasOptValid[i]) {
                hasValid[i] = true;
            } else if (fbValid[i]) {
                raw[i] = fbRaw[i];
                hasValid[i] = true;
            }
        }

        int firstValid = -1;
        int lastValid = -1;
        for (int i = 0; i < ND; i++) {
            if (hasValid[i]) {
                if (firstValid < 0) firstValid = i;
                lastValid = i;
            }
        }
        if (firstValid >= 0) {
            for (int i = 0; i < firstValid; i++) raw[i] = raw[firstValid];
            for (int i = lastValid + 1; i < ND; i++) raw[i] = raw[lastValid];
            for (int i = firstValid + 1; i < lastValid; i++) {
                if (!hasValid[i]) raw[i] = raw[i - 1];
            }
        }

        // Moving average smoothing (radius 3)
        double[] smoothed = new double[ND];
        for (int i = 0; i < ND; i++) {
            double sum = 0.0;
            int cnt = 0;
            for (int r = -3; r <= 3; r++) {
                int ii = Math.min(ND - 1, Math.max(0, i + r));
                sum += raw[ii];
                cnt++;
            }
            smoothed[i] = sum / cnt;
        }

        // PAVA isotonic regression (non-decreasing)
        double[] pavaVal = new double[ND];
        int[] pavaLen = new int[ND];
        int blocks = 0;
        for (int i = 0; i < ND; i++) {
            pavaVal[blocks] = smoothed[i];
            pavaLen[blocks] = 1;
            blocks++;
            while (blocks >= 2 && pavaVal[blocks - 2] > pavaVal[blocks - 1]) {
                int totalLen = pavaLen[blocks - 2] + pavaLen[blocks - 1];
                pavaVal[blocks - 2] = (pavaVal[blocks - 2] * pavaLen[blocks - 2]
                        + pavaVal[blocks - 1] * pavaLen[blocks - 1]) / totalLen;
                pavaLen[blocks - 2] = totalLen;
                blocks--;
            }
        }

        int idx = 0;
        for (int b = 0; b < blocks; b++) {
            double val = Math.max(H_MIN, Math.min(H_MAX, pavaVal[b]));
            for (int c = 0; c < pavaLen[b]; c++) {
                double d = D_MIN_IN + idx * D_STEP_IN;
                double chosen = val;
                if (hasOptValid[idx] && chosen < OPT_HOOD_MIN) chosen = OPT_HOOD_MIN;
                if (hasValid[idx] && !tbl.trilinear(d, 0.0, chosen, probe)) {
                    chosen = raw[idx];
                }
                if (idx > 0 && chosen < tbl.hoodOpt[idx - 1]) chosen = tbl.hoodOpt[idx - 1];
                tbl.hoodOpt[idx] = (float) chosen;
                idx++;
            }
        }
    }
}
