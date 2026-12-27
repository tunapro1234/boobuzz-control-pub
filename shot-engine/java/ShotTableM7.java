package org.firstinspires.ftc.teamcode.aim;

import java.io.BufferedInputStream;
import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;

/**
 * Standalone, zero-dependency Java 8 runtime O(1) M7 3D shot lookup table loader and
 * Shoot-on-the-Move (SOTM) solver.
 *
 * <p>Grid axes:
 * <ul>
 *   <li>{@code d} in {@code [dMin .. dMax]}, step {@code dStep} (inches)</li>
 *   <li>{@code v_rad} in {@code [vMin .. vMax]}, step {@code vStep} (in/s, + = toward goal)</li>
 *   <li>{@code hood} in {@code [hMin .. hMax]}, step {@code hStep} (normalized or degrees; {@code nh >= 1} supports fixed-hood shooters)</li>
 * </ul>
 *
 * <p>Quick FTC drop-in usage:
 * <pre>{@code
 * // From TeamCode/src/main/resources/messi7_shot_table.bin:
 * ShotTableM7 table = ShotTableM7.loadFromResource();
 *
 * // Or from Android assets (TeamCode/src/main/assets/messi7_shot_table.bin):
 * ShotTableM7 table = ShotTableM7.load(hardwareMap.appContext.getAssets().open("messi7_shot_table.bin"));
 *
 * // Or from Control Hub storage (/sdcard/FIRST/messi7_shot_table.bin):
 * ShotTableM7 table = ShotTableM7.loadFromFile(new File("/sdcard/FIRST/messi7_shot_table.bin"));
 *
 * // Zero-allocation hot-path lookup inside OpMode loop:
 * ShotTableM7.Result shot = new ShotTableM7.Result();
 * if (table.solveMoving(distIn, vRadInS, vTanInS, 0.0, 0.0, shot)) {
 *     double targetRpm = shot.rpm;
 *     double targetHood = shot.hood;
 *     double leadDeg = shot.leadYawDeg;
 * }
 * }</pre>
 *
 * <p>Hot-path lookups allocate zero objects when given a reusable {@link Result}.
 */
public final class ShotTableM7 {
    public static final int MAGIC = 0x4D375354; // "M7ST"
    public static final int VERSION = 1;
    public static final String DEFAULT_RESOURCE_PATH = "/messi7_shot_table.bin";
    public static final String RESOURCE_PATH = DEFAULT_RESOURCE_PATH;

    private static final double MAX_AIM_BIAS = 0.85;
    private static final double MAX_TAN_RATIO = 0.75;
    private static final double CORNER_WEIGHT_EPS = 1e-5;
    private static final double FALLBACK_HOOD_STEP_NORM = 0.005;
    private static final int MAX_SOLVE_ITERS = 4;
    private static final double CONVERGE_RPM_TOL = 2.0;
    private static final double FALLBACK_MAX_RPM = 6000.0;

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
        final double tableMaxRpm;
        final double maxKvCosTheta;
        final double fallbackHoodStep;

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
            this.vMax = nv > 1 ? (vMin + (nv - 1) * vStep) : vMin;
            this.hMin = hMin;
            this.hStep = hStep;
            this.nh = nh;
            this.hMax = nh > 1 ? (hMin + (nh - 1) * hStep) : hMin;
            this.hoodOpt = hoodOpt;
            this.rpmMin = rpmMin;
            this.rpmMax = rpmMax;
            this.tof = tof;
            this.entryDeg = entryDeg;

            double maxR = 0.0;
            for (int i = 0; i < rpmMax.length; i++) {
                float r = rpmMax[i];
                if (Float.isFinite(r) && r > maxR) {
                    maxR = r;
                }
            }
            this.tableMaxRpm = maxR > 0.0 ? maxR : FALLBACK_MAX_RPM;

            double maxProd = 0.0;
            for (int k = 0; k < nh; k++) {
                double h = hoodAt(k);
                double cosTh = Math.cos(Math.toRadians(thetaDeg(h)));
                double prod = kv(h) * Math.max(0.0, cosTh);
                if (Double.isFinite(prod) && prod > maxProd) {
                    maxProd = prod;
                }
            }
            this.maxKvCosTheta = maxProd;

            double hSpan = this.hMax - this.hMin;
            if (nh <= 1 || hSpan <= 0.0) {
                this.fallbackHoodStep = 0.0;
            } else if (hSpan <= 2.0) {
                this.fallbackHoodStep = FALLBACK_HOOD_STEP_NORM;
            } else {
                this.fallbackHoodStep = hSpan / 150.0;
            }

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

        double hoodAt(int k) {
            return nh > 1 ? (hMin + k * hStep) : hMin;
        }

        private boolean hasAnyValidStationaryHood(double d, double[] tmp) {
            for (int k = 0; k < nh; k++) {
                if (trilinear(d, 0.0, hoodAt(k), tmp)) return true;
            }
            return false;
        }

        double kv(double h) {
            if (dkv == 0.0) return kvMax;
            return kvMax - dkv * Math.exp(-h / hTau);
        }

        double thetaDeg(double h) {
            return theta0Deg + thetaSlopeDeg * h;
        }

        int idx(int i, int j, int k) {
            return (i * nv + j) * nh + k;
        }

        double lookupHoodOpt(double d) {
            if (nh <= 1) return hMin;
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
            if (d < dMin || d > dMax) {
                return false;
            }

            final int j0;
            final double fv;
            final int djMax;
            if (nv <= 1) {
                if (Math.abs(vRad - vMin) > 1e-4) return false;
                j0 = 0;
                fv = 0.0;
                djMax = 0;
            } else {
                if (vRad < vMin || vRad > vMax) return false;
                double uv = (vRad - vMin) / vStep;
                j0 = Math.min(nv - 2, Math.max(0, (int) Math.floor(uv)));
                fv = uv - j0;
                djMax = 1;
            }

            final double hc;
            final int k0;
            final double fh;
            final int dkMax;
            if (nh <= 1) {
                if (Math.abs(hood - hMin) > 1e-4) return false;
                hc = hMin;
                k0 = 0;
                fh = 0.0;
                dkMax = 0;
            } else {
                if (hood < hMin - 1e-6 || hood > hMax + 1e-6) return false;
                hc = Math.max(hMin, Math.min(hMax, hood));
                double uh = (hc - hMin) / hStep;
                k0 = Math.min(nh - 2, Math.max(0, (int) Math.floor(uh)));
                fh = uh - k0;
                dkMax = 1;
            }

            double ud = (d - dMin) / dStep;
            int i0 = Math.min(nd - 2, Math.max(0, (int) Math.floor(ud)));
            double fd = ud - i0;

            double kvQ = kv(hc);
            if (!Double.isFinite(kvQ) || kvQ <= 1e-9) {
                return false;
            }

            double rMin = 0.0;
            double rMax = 0.0;
            double tVal = 0.0;
            double eVal = 0.0;
            double wSum = 0.0;

            for (int di = 0; di <= 1; di++) {
                double wd = di == 0 ? (1.0 - fd) : fd;
                if (wd <= CORNER_WEIGHT_EPS) continue;
                for (int dj = 0; dj <= djMax; dj++) {
                    double fvW = djMax == 0 ? 1.0 : (dj == 0 ? (1.0 - fv) : fv);
                    double wdv = wd * fvW;
                    if (wdv <= CORNER_WEIGHT_EPS) continue;
                    for (int dk = 0; dk <= dkMax; dk++) {
                        double fhW = dkMax == 0 ? 1.0 : (dk == 0 ? (1.0 - fh) : fh);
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
                        double kvCorner = kv(hoodAt(k0 + dk));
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
            double invKvQ = 1.0 / (kvQ * wSum);
            out4[0] = rMin * invKvQ;
            out4[1] = rMax * invKvQ;
            out4[2] = tVal / wSum;
            out4[3] = eVal / wSum;
            return true;
        }
    }

    private final TableData table;
    private volatile double maxRpm;

    ShotTableM7(TableData table) {
        this(table, Double.NaN);
    }

    ShotTableM7(TableData table, double maxRpm) {
        if (table == null) {
            throw new IllegalArgumentException("table must not be null");
        }
        this.table = table;
        this.maxRpm = (Double.isFinite(maxRpm) && maxRpm > 0.0) ? maxRpm : table.tableMaxRpm;
    }

    /**
     * Loads a binary M7 shot table from any {@link InputStream} and closes the stream.
     * Works directly with Android FTC assets:
     * {@code ShotTableM7.load(hardwareMap.appContext.getAssets().open("messi7_shot_table.bin"))}.
     */
    public static ShotTableM7 load(InputStream in) throws IOException {
        if (in == null) {
            throw new IllegalArgumentException("InputStream must not be null");
        }
        return new ShotTableM7(readTableData(in));
    }

    /**
     * Loads a binary M7ST v1 shot table from a file on disk (e.g., {@code /sdcard/FIRST/messi7_shot_table.bin}).
     */
    public static ShotTableM7 loadFromFile(File file) throws IOException {
        if (file == null) {
            throw new IllegalArgumentException("File must not be null");
        }
        return load(new FileInputStream(file));
    }

    /** Convenience overload accepting a filesystem path string. */
    public static ShotTableM7 loadFromFile(String path) throws IOException {
        if (path == null || path.isEmpty()) {
            throw new IllegalArgumentException("File path must not be null or empty");
        }
        return loadFromFile(new File(path));
    }

    /**
     * Loads the default classpath resource {@value #DEFAULT_RESOURCE_PATH}
     * (e.g., {@code TeamCode/src/main/resources/messi7_shot_table.bin}).
     */
    public static ShotTableM7 loadFromResource() throws IOException {
        return loadFromResource(DEFAULT_RESOURCE_PATH);
    }

    /**
     * Loads a binary M7 shot table from a classpath resource
     * (e.g., {@code "/messi7_shot_table.bin"}).
     */
    public static ShotTableM7 loadFromResource(String resourcePath) throws IOException {
        String path = (resourcePath == null || resourcePath.isEmpty())
                ? DEFAULT_RESOURCE_PATH
                : resourcePath;
        InputStream res = ShotTableM7.class.getResourceAsStream(path);
        if (res == null && !path.startsWith("/")) {
            res = ShotTableM7.class.getResourceAsStream("/" + path);
        }
        if (res == null) {
            throw new IOException("Cannot locate M7 shot table resource: " + path);
        }
        return load(res);
    }

    private static TableData readTableData(InputStream raw) throws IOException {
        try (InputStream in = raw;
             DataInputStream dis = new DataInputStream(new BufferedInputStream(in))) {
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

            if (nd < 2 || dStep <= 0.0
                    || nv < 1 || (nv > 1 && vStep <= 0.0)
                    || nh < 1 || (nh > 1 && hStep <= 0.0)) {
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

    /**
     * Overrides the maximum shooter RPM used for lateral-velocity feasibility gating in
     * {@link #solveMoving}. Pass {@code Double.NaN} or {@code <= 0} to revert to the table's
     * auto-detected max RPM.
     *
     * @return {@code this} for fluent chaining.
     */
    public ShotTableM7 setMaxRpm(double maxRpm) {
        this.maxRpm = (Double.isFinite(maxRpm) && maxRpm > 0.0) ? maxRpm : table.tableMaxRpm;
        return this;
    }

    /** Returns the active maximum shooter RPM (table-derived unless overridden via {@link #setMaxRpm}). */
    public double getMaxRpm() {
        return maxRpm;
    }

    /** Returns the maximum finite {@code rpmMax} found in the loaded binary table. */
    public double tableMaxRpm() {
        return table.tableMaxRpm;
    }

    public double kv(double hood) {
        return table.kv(hood);
    }

    public double thetaDeg(double hood) {
        return table.thetaDeg(hood);
    }

    public double hoodOpt(double distIn) {
        return table.lookupHoodOpt(distIn);
    }

    public double dMin() { return table.dMin; }
    public double dMax() { return table.dMax; }
    public double dStep() { return table.dStep; }
    public int nd() { return table.nd; }

    public double vMin() { return table.vMin; }
    public double vMax() { return table.vMax; }
    public double vStep() { return table.vStep; }
    public int nv() { return table.nv; }

    public double hMin() { return table.hMin; }
    public double hMax() { return table.hMax; }
    public double hStep() { return table.hStep; }
    public int nh() { return table.nh; }

    public double kvMax() { return table.kvMax; }
    public double dkv() { return table.dkv; }
    public double hTau() { return table.hTau; }
    public double theta0Deg() { return table.theta0Deg; }
    public double thetaSlopeDeg() { return table.thetaSlopeDeg; }
    public double cd() { return table.cd; }
    public double launchZIn() { return table.launchZIn; }
    public double marginIn() { return table.marginIn; }

    public double minStationaryDistIn() {
        return table.minStatDistIn;
    }

    public double maxStationaryDistIn() {
        return table.maxStatDistIn;
    }

    /**
     * O(1) v0-space trilinear lookup into {@code out4 = {rpmMin, rpmMax, tofSec, entryDeg}}.
     * Returns false if out of bounds or any contributing corner is NaN.
     */
    public boolean trilinearLookup(double d, double vRad, double hood, double[] out4) {
        if (out4 == null || out4.length < 4) {
            throw new IllegalArgumentException("out4 must have length >= 4");
        }
        return table.trilinear(d, vRad, hood, out4);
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
        if (tbl.nh <= 1) {
            return tbl.hMin;
        }
        double hOpt = tbl.lookupHoodOpt(d);
        double bias = clampHoodBias(hoodBias);

        double hValidMin = Double.NaN;
        double hValidMax = Double.NaN;
        for (int k = 0; k < tbl.nh; k++) {
            double h = tbl.hoodAt(k);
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

    /** Convenience allocating stationary solve. */
    public Result solveStationary(double distIn, double aimBias, double hoodBias) {
        Result r = new Result();
        solveStationary(distIn, aimBias, hoodBias, r);
        return r;
    }

    /** Zero-allocation stationary solve writing into {@code out}. */
    public boolean solveStationary(double distIn, double aimBias, double hoodBias, Result out) {
        TableData tbl = this.table;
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

    /** Convenience allocating 3D Shoot-on-the-Move solve. */
    public Result solveMoving(double distIn, double vRadInS, double vTanInS,
                              double aimBias, double hoodBias) {
        Result r = new Result();
        solveMoving(distIn, vRadInS, vTanInS, aimBias, hoodBias, r);
        return r;
    }

    /**
     * Exact 3D Shoot-on-the-Move solver matching Messi7TableGen's drag cancellation and
     * bidirectional outward hood fallback. Zero allocation on the hot path.
     */
    public boolean solveMoving(double distIn, double vRadInS, double vTanInS,
                               double aimBias, double hoodBias, Result out) {
        TableData tbl = this.table;
        if (!Double.isFinite(distIn) || distIn < tbl.dMin || distIn > tbl.dMax) {
            out.fail("OOB_DIST", distIn, vRadInS, vTanInS);
            return false;
        }
        if (!Double.isFinite(vRadInS) || !Double.isFinite(vTanInS)) {
            out.fail("OOB_VRAD", distIn, vRadInS, vTanInS);
            return false;
        }
        double maxPossibleH = tbl.maxKvCosTheta * this.maxRpm;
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

        if (tbl.nh > 1 && tbl.fallbackHoodStep > 0.0) {
            double step = tbl.fallbackHoodStep;
            double hBase = Math.round(hoodTarget / step) * step;
            double maxSpan = Math.max(tbl.hMax - hBase, hBase - tbl.hMin) + step;
            for (double delta = 0.0; delta <= maxSpan + 1e-9; delta += step) {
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
            if (vRadEff < tbl.vMin - 1e-9 || vRadEff > tbl.vMax + 1e-9) {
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
        if (vRadEff < tbl.vMin - 1e-9 || vRadEff > tbl.vMax + 1e-9) {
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
        if (vRadEffFinal < tbl.vMin - 1e-9 || vRadEffFinal > tbl.vMax + 1e-9) {
            return "OOB_VRAD";
        }
        if (!tbl.trilinear(d, vRadEffFinal, hood, buf)) {
            return "NO_VALID_CELL";
        }

        fillValidResult(tbl, d, vRad, vTan, vRadEffFinal, hood, bias, leadRad, buf, out);
        return null;
    }
}
