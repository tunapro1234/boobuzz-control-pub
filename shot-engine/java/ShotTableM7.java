package org.firstinspires.ftc.teamcode.aim;

import java.io.BufferedInputStream;
import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Runtime O(1) M7 3D shot lookup table loader and Shoot-on-the-Move (SOTM) solver.
 *
 * Grid axes:
 *   d     in [dMin .. dMax], step dStep (in)
 *   v_rad in [vMin .. vMax], step vStep (in/s, + = toward goal)
 *   hood  in [hMin .. hMax], step hStep (normalized 0..1)
 *
 * Hot-path lookups allocate zero objects when given a reusable {@link Result}.
 */
public final class ShotTableM7 {
    private ShotTableM7() { }

    public static final int MAGIC = 0x4D375354; // "M7ST"
    public static final int VERSION = 1;
    public static final String RESOURCE_PATH = "/m7_shot_table.bin";

    private static final double MAX_AIM_BIAS = 0.85;
    private static final double MAX_TAN_RATIO = 0.75;
    private static final double CORNER_WEIGHT_EPS = 1e-5;
    private static final double FALLBACK_HOOD_STEP = 0.005;
    private static final int MAX_SOLVE_ITERS = 4;
    private static final double CONVERGE_RPM_TOL = 2.0;
    private static final double MAX_RPM = org.firstinspires.ftc.teamcode.config.RobotConstants.SHOOTER_MAX_RPM;

    /** Reusable zero-allocation result struct for stationary and moving solves. */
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
        final double kvMax;
        final double dkv;
        final double hTau;
        final double theta0Deg;
        final double thetaSlopeDeg;
        final double cd;
        final double launchZIn;
        final double marginIn;

        final double dMin;
        final double dStep;
        final int nd;
        final double dMax;

        final double vMin;
        final double vStep;
        final int nv;
        final double vMax;

        final double hMin;
        final double hStep;
        final int nh;
        final double hMax;

        final float[] hoodOpt;
        final float[] rpmMin;
        final float[] rpmMax;
        final float[] tof;
        final float[] entryDeg;

        final double minStatDistIn;
        final double maxStatDistIn;

        TableData(double kvMax, double dkv, double hTau, double theta0Deg, double thetaSlopeDeg,
                  double cd, double launchZIn, double marginIn,
                  double dMin, double dStep, int nd,
                  double vMin, double vStep, int nv,
                  double hMin, double hStep, int nh,
                  float[] hoodOpt, float[] rpmMin, float[] rpmMax, float[] tof, float[] entryDeg) {
            this.kvMax = kvMax;
            this.dkv = dkv;
            this.hTau = hTau;
            this.theta0Deg = theta0Deg;
            this.thetaSlopeDeg = thetaSlopeDeg;
            this.cd = cd;
            this.launchZIn = launchZIn;
            this.marginIn = marginIn;
            this.dMin = dMin;
            this.dStep = dStep;
            this.nd = nd;
            this.dMax = dMin + (nd - 1) * dStep;
            this.vMin = vMin;
            this.vStep = vStep;
            this.nv = nv;
            this.vMax = vMin + (nv - 1) * vStep;
            this.hMin = hMin;
            this.hStep = hStep;
            this.nh = nh;
            this.hMax = hMin + (nh - 1) * hStep;
            this.hoodOpt = hoodOpt;
            this.rpmMin = rpmMin;
            this.rpmMax = rpmMax;
            this.tof = tof;
            this.entryDeg = entryDeg;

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

        private boolean hasAnyValidStationaryHood(double d, double[] tmp) {
            for (int k = 0; k < nh; k++) {
                double h = hMin + k * hStep;
                if (trilinear(d, 0.0, h, tmp)) return true;
            }
            return false;
        }

        double kv(double h) {
            return kvMax - dkv * Math.exp(-h / hTau);
        }

        double thetaDeg(double h) {
            return theta0Deg + thetaSlopeDeg * h;
        }

        int idx(int i, int j, int k) {
            return (i * nv + j) * nh + k;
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
            if (d < dMin || d > dMax || vRad < vMin || vRad > vMax || hood < hMin || hood > hMax) {
                return false;
            }
            double ud = (d - dMin) / dStep;
            double uv = (vRad - vMin) / vStep;
            double uh = (hood - hMin) / hStep;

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
                        // Interpolate launch speed v0 = kv(h) * rpm so hood-dependent efficiency stays linear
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
            double invKvQ = 1.0 / (kv(hood) * wSum);
            out4[0] = rMin * invKvQ;
            out4[1] = rMax * invKvQ;
            out4[2] = tVal / wSum;
            out4[3] = eVal / wSum;
            return true;
        }
    }

    private static volatile TableData table;
    private static volatile boolean loadFailed = false;

    private static final AtomicBoolean rebuilding = new AtomicBoolean(false);
    private static final AtomicInteger rebuildSeqCounter = new AtomicInteger(0);
    private static volatile long lastRebuildMsVal = -1L;
    private static volatile String lastRebuildErrorVal = null;

    /**
     * Captures live physics & target-mouth tunables on the calling thread and rebuilds the M7 3D
     * table on a single low-priority daemon thread ({@code "m7-rebuild"}). Existing lookups stay
     * active and lock-free until the new table swaps in atomically.
     *
     * @return true if a rebuild was started, false if one is already running.
     */
    public static boolean startRebuildAsync() {
        if (!rebuilding.compareAndSet(false, true)) {
            return false;
        }
        final ShotTableM7Builder.Params params;
        try {
            params = ShotTableM7Builder.Params.captureLive();
        } catch (Throwable t) {
            lastRebuildMsVal = 0L;
            String msg = t.getMessage();
            lastRebuildErrorVal = (msg != null && !msg.isEmpty()) ? msg : t.getClass().getSimpleName();
            rebuildSeqCounter.incrementAndGet();
            rebuilding.set(false);
            return false;
        }
        Thread th = new Thread(new Runnable() {
            @Override
            public void run() {
                long t0 = System.nanoTime();
                try {
                    TableData built = ShotTableM7Builder.build(params);
                    long elapsed = Math.max(0L, (System.nanoTime() - t0) / 1_000_000L);
                    table = built;
                    loadFailed = false;
                    lastRebuildMsVal = elapsed;
                    lastRebuildErrorVal = null;
                } catch (Throwable t) {
                    long elapsed = Math.max(0L, (System.nanoTime() - t0) / 1_000_000L);
                    lastRebuildMsVal = elapsed;
                    String msg = t.getMessage();
                    lastRebuildErrorVal = (msg != null && !msg.isEmpty()) ? msg : t.getClass().getSimpleName();
                } finally {
                    rebuildSeqCounter.incrementAndGet();
                    rebuilding.set(false);
                }
            }
        }, "m7-rebuild");
        th.setDaemon(true);
        th.setPriority(Thread.MIN_PRIORITY);
        try {
            th.start();
        } catch (Throwable t) {
            lastRebuildMsVal = 0L;
            String msg = t.getMessage();
            lastRebuildErrorVal = (msg != null && !msg.isEmpty()) ? msg : t.getClass().getSimpleName();
            rebuildSeqCounter.incrementAndGet();
            rebuilding.set(false);
            return false;
        }
        return true;
    }

    public static boolean isRebuilding() {
        return rebuilding.get();
    }

    public static int rebuildSeq() {
        return rebuildSeqCounter.get();
    }

    public static long lastRebuildMs() {
        return lastRebuildMsVal;
    }

    public static String lastRebuildError() {
        return lastRebuildErrorVal;
    }

    private static final ThreadLocal<double[]> SCRATCH = new ThreadLocal<double[]>() {
        @Override
        protected double[] initialValue() {
            return new double[4];
        }
    };

    private static TableData getTable() {
        TableData t = table;
        if (t != null || loadFailed) return t;
        synchronized (ShotTableM7.class) {
            t = table;
            if (t != null || loadFailed) return t;
            try {
                t = loadTable();
                table = t;
                return t;
            } catch (IOException | RuntimeException e) {
                loadFailed = true;
                return null;
            }
        }
    }

    private static InputStream openTableStream() throws IOException {
        InputStream res = ShotTableM7.class.getResourceAsStream(RESOURCE_PATH);
        if (res != null) return res;
        String[] fallbacks = new String[] {
                "TeamCode/src/main/resources/m7_shot_table.bin",
                "../TeamCode/src/main/resources/m7_shot_table.bin",
                "../../TeamCode/src/main/resources/m7_shot_table.bin"
        };
        for (int i = 0; i < fallbacks.length; i++) {
            File f = new File(fallbacks[i]);
            if (f.isFile()) {
                return new FileInputStream(f);
            }
        }
        throw new IOException("Cannot locate m7_shot_table.bin on classpath or filesystem fallbacks");
    }

    private static TableData loadTable() throws IOException {
        try (InputStream raw = openTableStream();
             DataInputStream dis = new DataInputStream(new BufferedInputStream(raw))) {
            int magic = dis.readInt();
            int version = dis.readInt();
            if (magic != MAGIC || version != VERSION) {
                throw new IOException("Invalid M7 table header: magic=0x"
                        + Integer.toHexString(magic) + " version=" + version);
            }
            double kvMax = dis.readDouble();
            double dkv = dis.readDouble();
            double hTau = dis.readDouble();
            double theta0Deg = dis.readDouble();
            double thetaSlopeDeg = dis.readDouble();
            double cd = dis.readDouble();
            double launchZIn = dis.readDouble();
            double marginIn = dis.readDouble();

            double dMin = dis.readDouble();
            double dStep = dis.readDouble();
            int nd = dis.readInt();
            double vMin = dis.readDouble();
            double vStep = dis.readDouble();
            int nv = dis.readInt();
            double hMin = dis.readDouble();
            double hStep = dis.readDouble();
            int nh = dis.readInt();

            if (nd < 2 || nv < 2 || nh < 2 || dStep <= 0.0 || vStep <= 0.0 || hStep <= 0.0) {
                throw new IOException("Invalid M7 grid dimensions: " + nd + "x" + nv + "x" + nh);
            }

            float[] hoodOpt = new float[nd];
            for (int i = 0; i < nd; i++) hoodOpt[i] = dis.readFloat();

            int total = nd * nv * nh;
            float[] rpmMin = new float[total];
            float[] rpmMax = new float[total];
            float[] tof = new float[total];
            float[] entryDeg = new float[total];
            for (int i = 0; i < total; i++) rpmMin[i] = dis.readFloat();
            for (int i = 0; i < total; i++) rpmMax[i] = dis.readFloat();
            for (int i = 0; i < total; i++) tof[i] = dis.readFloat();
            for (int i = 0; i < total; i++) entryDeg[i] = dis.readFloat();

            return new TableData(
                    kvMax, dkv, hTau, theta0Deg, thetaSlopeDeg, cd, launchZIn, marginIn,
                    dMin, dStep, nd, vMin, vStep, nv, hMin, hStep, nh,
                    hoodOpt, rpmMin, rpmMax, tof, entryDeg);
        }
    }

    public static double kv(double hood) {
        TableData t = getTable();
        return t != null ? t.kv(hood) : Double.NaN;
    }

    public static double thetaDeg(double hood) {
        TableData t = getTable();
        return t != null ? t.thetaDeg(hood) : Double.NaN;
    }

    public static double hoodOpt(double distIn) {
        TableData t = getTable();
        return t != null ? t.lookupHoodOpt(distIn) : Double.NaN;
    }

    public static double dMin() {
        TableData t = getTable();
        return t != null ? t.dMin : Double.NaN;
    }

    public static double dMax() {
        TableData t = getTable();
        return t != null ? t.dMax : Double.NaN;
    }

    public static double vMin() {
        TableData t = getTable();
        return t != null ? t.vMin : Double.NaN;
    }

    public static double vMax() {
        TableData t = getTable();
        return t != null ? t.vMax : Double.NaN;
    }

    public static double hMin() {
        TableData t = getTable();
        return t != null ? t.hMin : Double.NaN;
    }

    public static double hMax() {
        TableData t = getTable();
        return t != null ? t.hMax : Double.NaN;
    }

    public static double minStationaryDistIn() {
        TableData t = getTable();
        return t != null ? t.minStatDistIn : Double.NaN;
    }

    public static double maxStationaryDistIn() {
        TableData t = getTable();
        return t != null ? t.maxStatDistIn : Double.NaN;
    }

    /**
     * O(1) v0-space trilinear lookup into out4 = {rpmMin, rpmMax, tofSec, entryDeg}.
     * Returns false if out of bounds or any corner with weight > 1e-5 is NaN.
     */
    public static boolean trilinearLookup(double d, double vRad, double hood, double[] out4) {
        if (out4 == null || out4.length < 4) {
            throw new IllegalArgumentException("out4 must have length >= 4");
        }
        TableData t = getTable();
        return t != null && t.trilinear(d, vRad, hood, out4);
    }

    private static double clampAimBias(double aimBias) {
        if (!Double.isFinite(aimBias)) return 0.0;
        return Math.max(-MAX_AIM_BIAS, Math.min(MAX_AIM_BIAS, aimBias));
    }

    private static double clampHoodBias(double hoodBias) {
        if (!Double.isFinite(hoodBias)) return 0.0;
        return Math.max(-1.0, Math.min(1.0, hoodBias));
    }

    /**
     * Computes target hood at (d, vRad=0) from hoodOpt(d) shifted by hoodBias in [-1, +1]
     * across the valid stationary hood range at distance d.
     */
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
        if (bias >= 1.0 - 1e-9) {
            return hValidMax;
        }
        if (bias <= -1.0 + 1e-9) {
            return hValidMin;
        }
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

    public static Result solveStationary(double distIn, double aimBias, double hoodBias) {
        Result r = new Result();
        solveStationary(distIn, aimBias, hoodBias, r);
        return r;
    }

    public static boolean solveStationary(double distIn, double aimBias, double hoodBias, Result out) {
        TableData tbl = getTable();
        if (tbl == null) {
            out.fail("NO_TABLE", distIn, 0.0, 0.0);
            return false;
        }
        if (!Double.isFinite(distIn) || distIn < tbl.dMin || distIn > tbl.dMax) {
            out.fail("OOB_DIST", distIn, 0.0, 0.0);
            return false;
        }
        double bias = clampAimBias(aimBias);
        double[] buf = out.buf;
        double targetHood = computeTargetHood(tbl, distIn, hoodBias, buf);
        if (!tbl.trilinear(distIn, 0.0, targetHood, buf)) {
            out.fail("NO_VALID_CELL", distIn, 0.0, 0.0);
            return false;
        }
        fillValidResult(tbl, distIn, 0.0, 0.0, 0.0, targetHood, bias, 0.0, buf, out);
        return true;
    }

    public static Result solveMoving(double distIn, double vRadInS, double vTanInS,
                                     double aimBias, double hoodBias) {
        Result r = new Result();
        solveMoving(distIn, vRadInS, vTanInS, aimBias, hoodBias, r);
        return r;
    }

    /**
     * Exact 3D Shoot-on-the-Move solver matching ShotTableGen's drag cancellation + bidirectional
     * outward hood fallback. Zero allocation on the hot path.
     */
    public static boolean solveMoving(double distIn, double vRadInS, double vTanInS,
                                      double aimBias, double hoodBias, Result out) {
        TableData tbl = getTable();
        if (tbl == null) {
            out.fail("NO_TABLE", distIn, vRadInS, vTanInS);
            return false;
        }
        if (!Double.isFinite(distIn) || distIn < tbl.dMin || distIn > tbl.dMax) {
            out.fail("OOB_DIST", distIn, vRadInS, vTanInS);
            return false;
        }
        if (!Double.isFinite(vRadInS) || !Double.isFinite(vTanInS)) {
            out.fail("OOB_VRAD", distIn, vRadInS, vTanInS);
            return false;
        }
        double maxPossibleH = tbl.kv(tbl.hMax) * MAX_RPM * Math.cos(Math.toRadians(tbl.thetaDeg(tbl.hMax)));
        if (Math.abs(vTanInS) > MAX_TAN_RATIO * maxPossibleH) {
            out.fail("TAN_EXCEEDS_H", distIn, vRadInS, vTanInS);
            return false;
        }

        double bias = clampAimBias(aimBias);
        double[] buf = out.buf;
        double hoodTarget = computeTargetHood(tbl, distIn, hoodBias, buf);

        double rpmSeed = Double.NaN;
        if (tbl.trilinear(distIn, 0.0, hoodTarget, buf)) {
            double rMid = 0.5 * (buf[0] + buf[1]);
            double rTol = 0.5 * (buf[1] - buf[0]);
            rpmSeed = rMid + bias * rTol;
        }

        String primaryReason = trySolveHood3D(tbl, distIn, vRadInS, vTanInS, hoodTarget, bias, rpmSeed, out);
        if (primaryReason == null) {
            return true;
        }

        boolean sawTan = "TAN_EXCEEDS_H".equals(primaryReason);
        boolean sawOobVrad = "OOB_VRAD".equals(primaryReason);
        boolean sawNoConv = "NO_CONVERGE".equals(primaryReason);

        double hBase = Math.round(hoodTarget * 200.0) / 200.0;
        double maxSpan = Math.max(tbl.hMax - hBase, hBase - tbl.hMin) + FALLBACK_HOOD_STEP;
        for (double delta = 0.0; delta <= maxSpan + 1e-9; delta += FALLBACK_HOOD_STEP) {
            double hFlat = hBase + delta;
            if (hFlat >= tbl.hMin - 1e-9 && hFlat <= tbl.hMax + 1e-9) {
                double hc = Math.max(tbl.hMin, Math.min(tbl.hMax, hFlat));
                String reason = trySolveHood3D(tbl, distIn, vRadInS, vTanInS, hc, bias, rpmSeed, out);
                if (reason == null) return true;
                if ("TAN_EXCEEDS_H".equals(reason)) sawTan = true;
                else if ("OOB_VRAD".equals(reason)) sawOobVrad = true;
                else if ("NO_CONVERGE".equals(reason)) sawNoConv = true;
            }
            if (delta > 0.0) {
                double hSteep = hBase - delta;
                if (hSteep >= tbl.hMin - 1e-9 && hSteep <= tbl.hMax + 1e-9) {
                    double hc = Math.max(tbl.hMin, Math.min(tbl.hMax, hSteep));
                    String reason = trySolveHood3D(tbl, distIn, vRadInS, vTanInS, hc, bias, rpmSeed, out);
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

    /** Returns null on success (and populates out), or a crisp blockReason on rejection. */
    private static String trySolveHood3D(TableData tbl, double d, double vRad, double vTan,
                                         double hood, double bias, double rpmSeed, Result out) {
        double[] buf = out.buf;
        double kv = tbl.kv(hood);
        double cosTh = Math.cos(Math.toRadians(tbl.thetaDeg(hood)));
        if (cosTh <= 1e-6) return "NO_VALID_CELL";

        double vRadEff = vRad;
        if (Math.abs(vTan) > 1e-6 && Double.isFinite(rpmSeed)) {
            double hSeed = kv * rpmSeed * cosTh;
            if (Math.abs(vTan) < hSeed) {
                vRadEff = vRad + Math.sqrt(hSeed * hSeed - vTan * vTan) - hSeed;
            }
        }

        double prevRpm = Double.NaN;
        double rpm = Double.NaN;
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

        // Final consistency evaluation at converged vRadEff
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
}
