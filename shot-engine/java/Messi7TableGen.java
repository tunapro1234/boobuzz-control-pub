package org.firstinspires.ftc.teamcode.aim;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.stream.IntStream;

/**
 * Offline Messi7 3D shot lookup table generator (3-error Robust Sigma/MC hoodOpt) and
 * 3D RK4 self-validator.
 *
 * <p>Outputs the exact {@code M7ST} v1 binary format (524,656 bytes) readable directly by
 * {@code ShotTableM7} and {@code Messi7Engine}:
 * <ul>
 *   <li>d     in [20.0 .. 110.0] in,   step 1.0 in   (ND = 91)</li>
 *   <li>v_rad in [-110.0 .. +80.0] in/s, step 10.0 in/s (NV = 20, + = toward goal)</li>
 *   <li>hood  in [0.10 .. 0.78],       step 0.04     (NH = 18)</li>
 * </ul>
 *
 * <p>Unlike M7 (which maximized pure RPM window width and drove hood too flat in mid-range),
 * Messi7 optimizes the combined 3-error hit probability across
 * {@code (sigmaRpm, sigmaThetaDeg, sigmaDistIn)} so teams can feed real {@code ShooterTunar}
 * and {@code EkfLocalizer} noise measurements directly via CLI flags.
 */
public final class Messi7TableGen {
    private Messi7TableGen() { }

    public static final int MAGIC = 0x4D375354; // "M7ST"
    public static final int VERSION = 1;

    public static final double IN_TO_M = 0.0254;
    public static final double M_TO_IN = 1.0 / IN_TO_M;
    public static final double G_MPS2 = 9.81;

    // Grid specification (exact M7ST v1 layout -> 524,656 bytes)
    public static final double D_MIN = 20.0;
    public static final double D_STEP = 1.0;
    public static final int ND = 91;

    public static final double V_MIN = -110.0;
    public static final double V_STEP = 10.0;
    public static final int NV = 20;

    public static final double H_MIN = 0.10;
    public static final double H_STEP = 0.04;
    public static final int NH = 18;

    // Physical & validity constants
    public static final double MOUTH_BOTTOM_Z_IN = 53.5;
    public static final double MOUTH_APEX_IN = 14.0;
    public static final double HIVE_TILT_DEG = 30.0;
    public static final double BALL_RADIUS_IN = 1.5;
    public static final double SCORE_HALF_IN = 0.5 * MOUTH_APEX_IN - BALL_RADIUS_IN; // 5.5 in
    public static final double MIN_RPM = 600.0;
    public static final double MAX_RPM = 3000.0;
    public static final double MIN_ENTRY_DEG = -55.0;
    public static final double MAX_ENTRY_DEG = 10.0;

    // Default real-match 3-axis uncertainty (override via --sigma-rpm / --sigma-theta / --sigma-dist)
    public static final double DEFAULT_SIGMA_RPM = 25.0;
    public static final double DEFAULT_SIGMA_THETA_DEG = 1.5;
    public static final double DEFAULT_SIGMA_DIST_IN = 2.0;

    // RK4 settings
    public static final double GEN_DT = 0.020;
    public static final double TRUTH_DT = 0.001;
    private static final double MAX_FLIGHT_TIME_S = 5.0;
    private static final double COARSE_RPM_STEP = 25.0;
    private static final int BISECT_ITERS = 24;

    // Scoring constants (matching verified shot_sim.js Messi7 Robust optimizer)
    private static final double PREFERRED_MAX_RPM = 1950.0;
    private static final double TARGET_ENTRY_DEG_M7 = -10.0;
    private static final double HOOD_OPT_SCAN_STEP = 0.005;
    private static final double MISS_LOW_IN = -24.0;

    public static final class Params {
        // Dec 19 FIT_A competition-calibrated shooter physics (regenerate for your own robot!)
        public double kvMax = 0.218962;
        public double dkv = 0.062925;
        public double hTau = 10.0;
        public double theta0Deg = 79.88;
        public double thetaSlopeDeg = -30.03;
        public double cd = 0.020;
        public double launchZIn = 10.0;
        public double marginIn = 2.0;

        public double sigmaRpm = DEFAULT_SIGMA_RPM;
        public double sigmaThetaDeg = DEFAULT_SIGMA_THETA_DEG;
        public double sigmaDistIn = DEFAULT_SIGMA_DIST_IN;

        public String outPath = "messi7_shot_table.bin";
        public String m7Path = "";
        public boolean compareM7 = false;

        public double sinTilt;
        public double cosTilt;
        public double zTargetIn;
        public double halfSpanIn;

        public Params() {
            initDerived();
        }

        public void initDerived() {
            double tiltRad = Math.toRadians(HIVE_TILT_DEG);
            sinTilt = Math.sin(tiltRad);
            cosTilt = Math.cos(tiltRad);
            zTargetIn = MOUTH_BOTTOM_Z_IN + 0.5 * MOUTH_APEX_IN * cosTilt;
            halfSpanIn = Math.max(0.5, 0.5 * MOUTH_APEX_IN - Math.max(0.0, marginIn));
        }

        public double kv(double hood) {
            return kvMax - dkv * Math.exp(-hood / hTau);
        }

        public double thetaDeg(double hood) {
            return theta0Deg + thetaSlopeDeg * hood;
        }
    }

    public static final class SimResult2D {
        public boolean crossed;
        public double sMouthIn;
        public double tofS;
        public double entryDeg;
        public double xCrossM;
        public double zCrossM;
        public double zMaxM;
        public double vxCrossMps;
        public double vzCrossMps;
    }

    public static final class SimResult3D {
        public boolean crossed;
        public double sMouthIn;
        public double yCrossIn;
        public double tofS;
        public double entryDeg;
        public double xCrossM;
    }

    public static final class CellResult {
        public float rpmMin = Float.NaN;
        public float rpmMax = Float.NaN;
        public float tof = Float.NaN;
        public float entryDeg = Float.NaN;
    }

    public static final class SensitivityResult {
        public boolean crossed;
        public double s0;
        public double entryDeg;
        public double tofS;
        public double errRpmIn;
        public double errThetaIn;
        public double errDistIn;
        public double sigmaTotalIn;
        public double sigmaPosIn;
        public double sigmaNegIn;
        public double zHi;
        public double zLo;
        public double zScore;
        public double analyticHitProb;
    }

    public static final class McSummary {
        public double nearAvgPct;
        public double midAvgPct;
        public double farAvgPct;
        public double allAvgPct;
        public double minHitPct;
        public double minHitDistIn;
        public int nanOrInfCount;
    }

    public static final class TableData {
        public double kvMax, dkv, hTau, theta0Deg, thetaSlopeDeg, cd, launchZIn, marginIn;
        public double dMin, dStep;
        public int nd;
        public double vMin, vStep;
        public int nv;
        public double hMin, hStep;
        public int nh;
        public float[] hoodOpt;
        public float[] rpmMin;
        public float[] rpmMax;
        public float[] tof;
        public float[] entryDeg;

        public double sinTilt;
        public double cosTilt;
        public double zTargetIn;
        public double halfSpanIn;

        public void initDerived() {
            double tiltRad = Math.toRadians(HIVE_TILT_DEG);
            sinTilt = Math.sin(tiltRad);
            cosTilt = Math.cos(tiltRad);
            zTargetIn = MOUTH_BOTTOM_Z_IN + 0.5 * MOUTH_APEX_IN * cosTilt;
            halfSpanIn = Math.max(0.5, 0.5 * MOUTH_APEX_IN - Math.max(0.0, marginIn));
        }

        public double kv(double h) {
            return kvMax - dkv * Math.exp(-h / hTau);
        }

        public double thetaDeg(double h) {
            return theta0Deg + thetaSlopeDeg * h;
        }

        public int idx(int i, int j, int k) {
            return (i * nv + j) * nh + k;
        }

        public boolean isCellValid(int i, int j, int k) {
            int idx = idx(i, j, k);
            return Float.isFinite(rpmMin[idx]) && Float.isFinite(rpmMax[idx])
                    && Float.isFinite(tof[idx]) && Float.isFinite(entryDeg[idx]);
        }

        public double lookupHoodOpt(double d) {
            if (d <= dMin) return hoodOpt[0];
            double dMax = dMin + (nd - 1) * dStep;
            if (d >= dMax) return hoodOpt[nd - 1];
            double u = (d - dMin) / dStep;
            int i0 = Math.min(nd - 2, Math.max(0, (int) Math.floor(u)));
            double f = u - i0;
            return hoodOpt[i0] + f * (hoodOpt[i0 + 1] - hoodOpt[i0]);
        }

        public boolean trilinear(double d, double vRad, double hood, double[] out4) {
            double dMax = dMin + (nd - 1) * dStep;
            double vMax = vMin + (nv - 1) * vStep;
            double hMax = hMin + (nh - 1) * hStep;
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

            double rMin = 0.0, rMax = 0.0, tVal = 0.0, eVal = 0.0;
            double wSum = 0.0;
            for (int di = 0; di <= 1; di++) {
                double wd = di == 0 ? (1.0 - fd) : fd;
                if (wd <= 1e-5) continue;
                for (int dj = 0; dj <= 1; dj++) {
                    double wdv = wd * (dj == 0 ? (1.0 - fv) : fv);
                    if (wdv <= 1e-5) continue;
                    for (int dk = 0; dk <= 1; dk++) {
                        double fhW = dk == 0 ? (1.0 - fh) : fh;
                        if (fhW <= 1e-5) continue;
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
            double invKvQ = 1.0 / (kv(hood) * wSum);
            out4[0] = rMin * invKvQ;
            out4[1] = rMax * invKvQ;
            out4[2] = tVal / wSum;
            out4[3] = eVal / wSum;
            return true;
        }
    }

    static final class Shot3DSolution {
        boolean valid;
        double hood;
        double rpm;
        double leadDeg;
        double tof;
        double entryDeg;
        double vRadEff;
    }

    // Standard normal CDF (Abramowitz & Stegun 7.1.26, max error < 1.5e-7)
    public static double normCdf(double x) {
        if (x < -8.0) return 0.0;
        if (x > 8.0) return 1.0;
        double sign = x < 0.0 ? -1.0 : 1.0;
        double z = Math.abs(x) / Math.sqrt(2.0);
        double t = 1.0 / (1.0 + 0.3275911 * z);
        double poly = (((((1.061405429 * t - 1.453152027) * t)
                + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t;
        double erf = 1.0 - poly * Math.exp(-z * z);
        return 0.5 * (1.0 + sign * erf);
    }

    // Cubic Hermite evaluation on tau in [0, 1]
    private static double hermiteVal(double y0, double m0, double y1, double m1, double tau) {
        double t2 = tau * tau;
        double t3 = t2 * tau;
        double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        double h10 = t3 - 2.0 * t2 + tau;
        double h01 = -2.0 * t3 + 3.0 * t2;
        double h11 = t3 - t2;
        return h00 * y0 + h10 * m0 + h01 * y1 + h11 * m1;
    }

    private static double hermiteDeriv(double y0, double m0, double y1, double m1, double tau) {
        double t2 = tau * tau;
        double dh00 = 6.0 * t2 - 6.0 * tau;
        double dh10 = 3.0 * t2 - 4.0 * tau + 1.0;
        double dh01 = -6.0 * t2 + 6.0 * tau;
        double dh11 = 3.0 * t2 - 2.0 * tau;
        return dh00 * y0 + dh10 * m0 + dh01 * y1 + dh11 * m1;
    }

    private static double solveHermiteRoot(double f0, double m0, double f1, double m1) {
        double lo = 0.0;
        double hi = 1.0;
        double tau = f0 / (f0 - f1);
        if (!Double.isFinite(tau) || tau <= 0.0 || tau >= 1.0) tau = 0.5;
        for (int it = 0; it < 12; it++) {
            double val = hermiteVal(f0, m0, f1, m1, tau);
            if (Math.abs(val) < 1e-13) break;
            if (val > 0.0) {
                lo = tau;
            } else {
                hi = tau;
            }
            double df = hermiteDeriv(f0, m0, f1, m1, tau);
            double next = Math.abs(df) > 1e-12 ? (tau - val / df) : 0.5 * (lo + hi);
            if (next <= lo || next >= hi) {
                next = 0.5 * (lo + hi);
            }
            tau = next;
        }
        return tau;
    }

    /**
     * Exact 2D RK4 + quadratic drag + cubic Hermite mouth crossing.
     */
    public static SimResult2D simulate2D(double dIn, double vRadInPerS, double hood, double rpm,
                                         double dThetaDeg, double dt, double kvMax, double dkv,
                                         double hTau, double theta0Deg, double thetaSlopeDeg,
                                         double cd, double launchZIn,
                                         double zTargetIn, double sinTilt, double cosTilt) {
        SimResult2D res = new SimResult2D();
        double kv = kvMax - dkv * Math.exp(-hood / hTau);
        double v0 = kv * rpm * IN_TO_M;
        double th = Math.toRadians(theta0Deg + thetaSlopeDeg * hood + dThetaDeg);
        double vx = v0 * Math.cos(th) + vRadInPerS * IN_TO_M;
        double vz = v0 * Math.sin(th);
        double x = 0.0;
        double z = launchZIn * IN_TO_M;
        double zMax = z;

        double dM = dIn * IN_TO_M;
        double zTargetM = zTargetIn * IN_TO_M;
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

            double f0 = (x - dM) * (-cosTilt) + (z - zTargetM) * sinTilt;
            double f1 = (nx - dM) * (-cosTilt) + (nz - zTargetM) * sinTilt;

            if (f0 > 0.0 && f1 <= 0.0) {
                double nsp = Math.hypot(nvx, nvz);
                double nax = -cd * nsp * nvx;
                double naz = -G_MPS2 - cd * nsp * nvz;

                double df0 = (-vx * cosTilt + vz * sinTilt) * dt;
                double df1 = (-nvx * cosTilt + nvz * sinTilt) * dt;
                double tau = solveHermiteRoot(f0, df0, f1, df1);

                double xc = hermiteVal(x, vx * dt, nx, nvx * dt, tau);
                double zc = hermiteVal(z, vz * dt, nz, nvz * dt, tau);
                double vxc = hermiteVal(vx, ax0 * dt, nvx, nax * dt, tau);
                double vzc = hermiteVal(vz, az0 * dt, nvz, naz * dt, tau);

                if (zc > zMax) zMax = zc;

                if (xc > 0.0 && (-vxc * cosTilt + vzc * sinTilt) < 0.0) {
                    res.crossed = true;
                    res.xCrossM = xc;
                    res.zCrossM = zc;
                    res.zMaxM = zMax;
                    res.sMouthIn = ((xc - dM) * sinTilt + (zc - zTargetM) * cosTilt) * M_TO_IN;
                    res.tofS = t + tau * dt;
                    res.vxCrossMps = vxc;
                    res.vzCrossMps = vzc;
                    res.entryDeg = Math.toDegrees(Math.atan2(vzc, vxc));
                    return res;
                }
            }

            if (nz > zMax) zMax = nz;
            x = nx;
            z = nz;
            vx = nvx;
            vz = nvz;
            t += dt;

            if (z < 0.0 && vz < 0.0) break;
            if (x > dM + 3.0 && f1 < 0.0) break;
        }
        res.zMaxM = zMax;
        return res;
    }

    /**
     * Exact 3D RK4 + quadratic drag + cubic Hermite mouth crossing.
     */
    public static SimResult3D simulate3D(double dIn, double vRadInPerS, double vTanInPerS,
                                         double hood, double rpm, double leadRad,
                                         double dt, TableData tbl) {
        SimResult3D res = new SimResult3D();
        double kv = tbl.kv(hood);
        double v0 = kv * rpm * IN_TO_M;
        double th = Math.toRadians(tbl.thetaDeg(hood));
        double hSpeed = v0 * Math.cos(th);
        double cosLead = Math.cos(leadRad);
        double sinLead = Math.sin(leadRad);

        double vx = hSpeed * cosLead + vRadInPerS * IN_TO_M;
        double vy = hSpeed * sinLead + vTanInPerS * IN_TO_M;
        double vz = v0 * Math.sin(th);
        double x = 0.0;
        double y = 0.0;
        double z = tbl.launchZIn * IN_TO_M;

        double dM = dIn * IN_TO_M;
        double zTargetM = tbl.zTargetIn * IN_TO_M;
        double cd = tbl.cd;
        double t = 0.0;

        int maxSteps = (int) Math.ceil(MAX_FLIGHT_TIME_S / dt);
        for (int step = 0; step < maxSteps; step++) {
            double sp0 = Math.sqrt(vx * vx + vy * vy + vz * vz);
            double ax0 = -cd * sp0 * vx;
            double ay0 = -cd * sp0 * vy;
            double az0 = -G_MPS2 - cd * sp0 * vz;

            double vx1 = vx + 0.5 * dt * ax0;
            double vy1 = vy + 0.5 * dt * ay0;
            double vz1 = vz + 0.5 * dt * az0;
            double sp1 = Math.sqrt(vx1 * vx1 + vy1 * vy1 + vz1 * vz1);
            double ax1 = -cd * sp1 * vx1;
            double ay1 = -cd * sp1 * vy1;
            double az1 = -G_MPS2 - cd * sp1 * vz1;

            double vx2 = vx + 0.5 * dt * ax1;
            double vy2 = vy + 0.5 * dt * ay1;
            double vz2 = vz + 0.5 * dt * az1;
            double sp2 = Math.sqrt(vx2 * vx2 + vy2 * vy2 + vz2 * vz2);
            double ax2 = -cd * sp2 * vx2;
            double ay2 = -cd * sp2 * vy2;
            double az2 = -G_MPS2 - cd * sp2 * vz2;

            double vx3 = vx + dt * ax2;
            double vy3 = vy + dt * ay2;
            double vz3 = vz + dt * az2;
            double sp3 = Math.sqrt(vx3 * vx3 + vy3 * vy3 + vz3 * vz3);
            double ax3 = -cd * sp3 * vx3;
            double ay3 = -cd * sp3 * vy3;
            double az3 = -G_MPS2 - cd * sp3 * vz3;

            double nx = x + (dt / 6.0) * (vx + 2.0 * vx1 + 2.0 * vx2 + vx3);
            double ny = y + (dt / 6.0) * (vy + 2.0 * vy1 + 2.0 * vy2 + vy3);
            double nz = z + (dt / 6.0) * (vz + 2.0 * vz1 + 2.0 * vz2 + vz3);
            double nvx = vx + (dt / 6.0) * (ax0 + 2.0 * ax1 + 2.0 * ax2 + ax3);
            double nvy = vy + (dt / 6.0) * (ay0 + 2.0 * ay1 + 2.0 * ay2 + ay3);
            double nvz = vz + (dt / 6.0) * (az0 + 2.0 * az1 + 2.0 * az2 + az3);

            double f0 = (x - dM) * (-tbl.cosTilt) + (z - zTargetM) * tbl.sinTilt;
            double f1 = (nx - dM) * (-tbl.cosTilt) + (nz - zTargetM) * tbl.sinTilt;

            if (f0 > 0.0 && f1 <= 0.0) {
                double nsp = Math.sqrt(nvx * nvx + nvy * nvy + nvz * nvz);
                double nax = -cd * nsp * nvx;
                double nay = -cd * nsp * nvy;
                double naz = -G_MPS2 - cd * nsp * nvz;

                double df0 = (-vx * tbl.cosTilt + vz * tbl.sinTilt) * dt;
                double df1 = (-nvx * tbl.cosTilt + nvz * tbl.sinTilt) * dt;
                double tau = solveHermiteRoot(f0, df0, f1, df1);

                double xc = hermiteVal(x, vx * dt, nx, nvx * dt, tau);
                double yc = hermiteVal(y, vy * dt, ny, nvy * dt, tau);
                double zc = hermiteVal(z, vz * dt, nz, nvz * dt, tau);
                double vxc = hermiteVal(vx, ax0 * dt, nvx, nax * dt, tau);
                double vzc = hermiteVal(vz, az0 * dt, nvz, naz * dt, tau);

                if (xc > 0.0 && (-vxc * tbl.cosTilt + vzc * tbl.sinTilt) < 0.0) {
                    res.crossed = true;
                    res.xCrossM = xc;
                    res.sMouthIn = ((xc - dM) * tbl.sinTilt + (zc - zTargetM) * tbl.cosTilt) * M_TO_IN;
                    res.yCrossIn = yc * M_TO_IN;
                    res.tofS = t + tau * dt;
                    res.entryDeg = Math.toDegrees(Math.atan2(vzc, vxc));
                    return res;
                }
            }

            x = nx;
            y = ny;
            z = nz;
            vx = nvx;
            vy = nvy;
            vz = nvz;
            t += dt;

            if (z < 0.0 && vz < 0.0) break;
            if (x > dM + 3.0 && f1 < 0.0) break;
        }
        return res;
    }

    private static double bisectRpmForS(double dIn, double vRadInPerS, double hood, double targetS,
                                        double loRpm, double hiRpm, Params p) {
        double lo = loRpm;
        double hi = hiRpm;
        for (int it = 0; it < BISECT_ITERS; it++) {
            double mid = 0.5 * (lo + hi);
            SimResult2D r = simulate2D(dIn, vRadInPerS, hood, mid, 0.0, GEN_DT,
                    p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                    p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);
            if (r.crossed && r.sMouthIn >= targetS) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        return 0.5 * (lo + hi);
    }

    public static CellResult solveCell(double dIn, double vRadInPerS, double hood, Params p) {
        CellResult out = new CellResult();

        double loTarget = -p.halfSpanIn;
        double hiTarget = +p.halfSpanIn;

        double prevRpm = MIN_RPM;
        SimResult2D prevSim = simulate2D(dIn, vRadInPerS, hood, prevRpm, 0.0, GEN_DT,
                p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);
        if (prevSim.crossed && prevSim.sMouthIn > loTarget) {
            return out;
        }

        double minBracketLo = Double.NaN, minBracketHi = Double.NaN;
        double maxBracketLo = Double.NaN, maxBracketHi = Double.NaN;

        int steps = (int) Math.round((MAX_RPM - MIN_RPM) / COARSE_RPM_STEP);
        for (int s = 1; s <= steps; s++) {
            double rpm = (s == steps) ? MAX_RPM : (MIN_RPM + s * COARSE_RPM_STEP);
            SimResult2D curSim = simulate2D(dIn, vRadInPerS, hood, rpm, 0.0, GEN_DT,
                    p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                    p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);

            boolean prevAboveLo = prevSim.crossed && prevSim.sMouthIn >= loTarget;
            boolean curAboveLo = curSim.crossed && curSim.sMouthIn >= loTarget;
            if (Double.isNaN(minBracketLo) && !prevAboveLo && curAboveLo) {
                minBracketLo = prevRpm;
                minBracketHi = rpm;
            }

            boolean prevAboveHi = prevSim.crossed && prevSim.sMouthIn >= hiTarget;
            boolean curAboveHi = curSim.crossed && curSim.sMouthIn >= hiTarget;
            if (Double.isNaN(maxBracketLo) && !prevAboveHi && curAboveHi) {
                maxBracketLo = prevRpm;
                maxBracketHi = rpm;
                break;
            }

            prevRpm = rpm;
            prevSim = curSim;
        }

        if (Double.isNaN(minBracketLo) || Double.isNaN(maxBracketLo)) {
            return out;
        }

        double rpmMin = bisectRpmForS(dIn, vRadInPerS, hood, loTarget, minBracketLo, minBracketHi, p);
        double rpmMax = bisectRpmForS(dIn, vRadInPerS, hood, hiTarget, maxBracketLo, maxBracketHi, p);
        if (!(rpmMin >= MIN_RPM && rpmMax <= MAX_RPM && rpmMin < rpmMax)) {
            return out;
        }

        double rpmMid = 0.5 * (rpmMin + rpmMax);
        SimResult2D simMin = simulate2D(dIn, vRadInPerS, hood, rpmMin, 0.0, GEN_DT,
                p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);
        SimResult2D simMid = simulate2D(dIn, vRadInPerS, hood, rpmMid, 0.0, GEN_DT,
                p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);
        SimResult2D simMax = simulate2D(dIn, vRadInPerS, hood, rpmMax, 0.0, GEN_DT,
                p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);

        if (!simMin.crossed || !simMid.crossed || !simMax.crossed) return out;
        if (simMin.entryDeg < MIN_ENTRY_DEG || simMin.entryDeg > MAX_ENTRY_DEG) return out;
        if (simMid.entryDeg < MIN_ENTRY_DEG || simMid.entryDeg > MAX_ENTRY_DEG) return out;
        if (simMax.entryDeg < MIN_ENTRY_DEG || simMax.entryDeg > MAX_ENTRY_DEG) return out;

        out.rpmMin = (float) rpmMin;
        out.rpmMax = (float) rpmMax;
        out.tof = (float) simMid.tofS;
        out.entryDeg = (float) simMid.entryDeg;
        return out;
    }

    /**
     * Evaluates 3-axis sensitivity (RPM, launch angle theta, radial distance) and asymmetric
     * Gaussian scoring probability across the physical HIVE mouth ({@code ±5.5"} clean aperture).
     */
    public static SensitivityResult evaluateSensitivity(double dIn, double vRadInPerS, double hood,
                                                        double rpm, Params p) {
        SensitivityResult sr = new SensitivityResult();
        SimResult2D nom = simulate2D(dIn, vRadInPerS, hood, rpm, 0.0, GEN_DT,
                p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);
        if (!nom.crossed) {
            sr.crossed = false;
            sr.s0 = Double.NaN;
            sr.entryDeg = Double.NaN;
            sr.tofS = nom.tofS;
            sr.zScore = 0.0;
            sr.analyticHitProb = 0.0;
            return sr;
        }

        double s0 = nom.sMouthIn;
        double sRHi = simMouthS(dIn, vRadInPerS, hood, rpm + p.sigmaRpm, 0.0, p);
        double sRLo = simMouthS(dIn, vRadInPerS, hood, Math.max(200.0, rpm - p.sigmaRpm), 0.0, p);
        double sTHi = simMouthS(dIn, vRadInPerS, hood, rpm, +p.sigmaThetaDeg, p);
        double sTLo = simMouthS(dIn, vRadInPerS, hood, rpm, -p.sigmaThetaDeg, p);
        double sDHi = simMouthS(dIn + p.sigmaDistIn, vRadInPerS, hood, rpm, 0.0, p);
        double sDLo = simMouthS(Math.max(4.0, dIn - p.sigmaDistIn), vRadInPerS, hood, rpm, 0.0, p);

        double dRHi = sRHi - s0, dRLo = sRLo - s0;
        double dTHi = sTHi - s0, dTLo = sTLo - s0;
        double dDHi = sDHi - s0, dDLo = sDLo - s0;

        double errRpm = 0.5 * (Math.abs(dRHi) + Math.abs(dRLo));
        double errTheta = 0.5 * (Math.abs(dTHi) + Math.abs(dTLo));
        double errDist = 0.5 * (Math.abs(dDHi) + Math.abs(dDLo));

        double spR = Math.max(0.0, Math.max(dRHi, dRLo));
        double spT = Math.max(0.0, Math.max(dTHi, dTLo));
        double spD = Math.max(0.0, Math.max(dDHi, dDLo));
        double snR = Math.max(0.0, Math.max(-dRHi, -dRLo));
        double snT = Math.max(0.0, Math.max(-dTHi, -dTLo));
        double snD = Math.max(0.0, Math.max(-dDHi, -dDLo));

        double sigmaPos = Math.max(0.08, Math.sqrt(spR * spR + spT * spT + spD * spD));
        double sigmaNeg = Math.max(0.08, Math.sqrt(snR * snR + snT * snT + snD * snD));

        double marginHi = SCORE_HALF_IN - s0;
        double marginLo = s0 + SCORE_HALF_IN;
        double zHi = marginHi / sigmaPos;
        double zLo = marginLo / sigmaNeg;
        double zScore = Math.min(zHi, zLo);

        double pMissHi = 1.0 - normCdf(zHi);
        double pMissLo = 1.0 - normCdf(zLo);
        double hitProb = Math.max(0.0, Math.min(1.0, 1.0 - pMissHi - pMissLo));

        sr.crossed = true;
        sr.s0 = s0;
        sr.entryDeg = nom.entryDeg;
        sr.tofS = nom.tofS;
        sr.errRpmIn = errRpm;
        sr.errThetaIn = errTheta;
        sr.errDistIn = errDist;
        sr.sigmaTotalIn = Math.sqrt(errRpm * errRpm + errTheta * errTheta + errDist * errDist);
        sr.sigmaPosIn = sigmaPos;
        sr.sigmaNegIn = sigmaNeg;
        sr.zHi = zHi;
        sr.zLo = zLo;
        sr.zScore = zScore;
        sr.analyticHitProb = hitProb;
        return sr;
    }

    private static double simMouthS(double dIn, double vRadInPerS, double hood, double rpm,
                                    double dThetaDeg, Params p) {
        SimResult2D r = simulate2D(dIn, vRadInPerS, hood, rpm, dThetaDeg, GEN_DT,
                p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);
        return r.crossed ? r.sMouthIn : MISS_LOW_IN;
    }

    /** Exact verified Messi7 3-error Robust score (matching shot_sim.js). */
    public static double scoreMessi7(SensitivityResult ev, double rpm) {
        double pHit = ev.analyticHitProb;
        double zCapped = Math.min(ev.zScore, 5.5);
        double rpmPen;
        if (rpm > PREFERRED_MAX_RPM) {
            double over = rpm - PREFERRED_MAX_RPM;
            rpmPen = 0.00018 * over + (over > 350.0 ? 0.0008 * (over - 350.0) : 0.0);
        } else {
            rpmPen = 0.000012 * Math.max(0.0, rpm - 1100.0);
        }
        return pHit * 100.0 + zCapped * 4.5 - rpmPen * 20.0;
    }

    /** Legacy M7 stationary score (used only for baseline --compare-m7 when no m7 file is given). */
    private static double scoreM7Legacy(CellResult c) {
        double rpmMid = 0.5 * (c.rpmMin + c.rpmMax);
        double tol = 0.5 * (c.rpmMax - c.rpmMin);
        double dEnt = c.entryDeg - TARGET_ENTRY_DEG_M7;
        double entryPen = 0.008 * dEnt * dEnt;
        double ascPen = c.entryDeg > 0.0 ? (0.06 * c.entryDeg * c.entryDeg) : 0.0;
        double rpmPen = 0.03 * Math.max(0.0, rpmMid - 1100.0);
        if (rpmMid > PREFERRED_MAX_RPM) {
            rpmPen += 200.0 + 0.5 * (rpmMid - PREFERRED_MAX_RPM);
        }
        return tol - entryPen - ascPen - rpmPen;
    }

    private static float[] smoothAndMonotonize(double[] raw, boolean[] hasValid, TableData tbl, int smoothRadius) {
        double hMax = H_MIN + (NH - 1) * H_STEP;

        int firstValid = -1, lastValid = -1;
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

        double[] smoothed = new double[ND];
        for (int i = 0; i < ND; i++) {
            double sum = 0.0;
            int cnt = 0;
            for (int r = -smoothRadius; r <= smoothRadius; r++) {
                int ii = Math.min(ND - 1, Math.max(0, i + r));
                sum += raw[ii];
                cnt++;
            }
            smoothed[i] = sum / cnt;
        }

        // Pool Adjacent Violators Algorithm (PAVA) for strict monotonic non-decreasing hood(d)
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

        float[] out = new float[ND];
        int idx = 0;
        double[] probe = new double[4];
        for (int b = 0; b < blocks; b++) {
            double val = Math.max(H_MIN, Math.min(hMax, pavaVal[b]));
            for (int c = 0; c < pavaLen[b]; c++) {
                double d = D_MIN + idx * D_STEP;
                double chosen = val;
                if (hasValid[idx] && !tbl.trilinear(d, 0.0, chosen, probe)) {
                    chosen = raw[idx];
                }
                if (idx > 0 && chosen < out[idx - 1]) {
                    chosen = out[idx - 1];
                }
                out[idx] = (float) chosen;
                idx++;
            }
        }
        return out;
    }

    /**
     * Computes 3-error Robust Messi7 {@code hoodOpt[0..ND-1]} curve directly optimizing runtime
     * {@code (hood, rpmMid)} hit probability across {@code (sigmaRpm, sigmaThetaDeg, sigmaDistIn)}.
     */
    private static float[] computeMessi7HoodOpt(Params p, TableData tbl) {
        double hMax = H_MIN + (NH - 1) * H_STEP;
        int nScan = (int) Math.round((hMax - H_MIN) / HOOD_OPT_SCAN_STEP) + 1;
        double[] raw = new double[ND];
        boolean[] hasValid = new boolean[ND];

        IntStream.range(0, ND).parallel().forEach(i -> {
            double d = D_MIN + i * D_STEP;
            double bestScore = -1e18;
            double bestH = H_MIN;
            boolean found = false;
            double[] probe = new double[4];
            for (int m = 0; m < nScan; m++) {
                double h = Math.min(hMax, H_MIN + m * HOOD_OPT_SCAN_STEP);
                if (!tbl.trilinear(d, 0.0, h, probe)) continue;
                double rpmMid = 0.5 * (probe[0] + probe[1]);
                double ent = probe[3];
                if (!Double.isFinite(rpmMid) || ent < MIN_ENTRY_DEG || ent > MAX_ENTRY_DEG) continue;
                SensitivityResult ev = evaluateSensitivity(d, 0.0, h, rpmMid, p);
                if (!ev.crossed || ev.entryDeg < MIN_ENTRY_DEG || ev.entryDeg > MAX_ENTRY_DEG) continue;
                double sc = scoreMessi7(ev, rpmMid);
                if (!found || sc > bestScore) {
                    found = true;
                    bestScore = sc;
                    bestH = h;
                }
            }
            raw[i] = bestH;
            hasValid[i] = found;
        });

        return smoothAndMonotonize(raw, hasValid, tbl, 2);
    }

    private static float[] computeM7LegacyHoodOpt(Params p, TableData tbl) {
        double hMax = H_MIN + (NH - 1) * H_STEP;
        int nScan = (int) Math.round((hMax - H_MIN) / HOOD_OPT_SCAN_STEP) + 1;
        double[] raw = new double[ND];
        boolean[] hasValid = new boolean[ND];

        IntStream.range(0, ND).parallel().forEach(i -> {
            double d = D_MIN + i * D_STEP;
            double bestScore = -1e18;
            double bestH = H_MIN;
            boolean found = false;
            double[] probe = new double[4];
            for (int m = 0; m < nScan; m++) {
                double h = Math.min(hMax, H_MIN + m * HOOD_OPT_SCAN_STEP);
                CellResult c = solveCell(d, 0.0, h, p);
                if (!Float.isFinite(c.rpmMin)) continue;
                if (!tbl.trilinear(d, 0.0, h, probe)) continue;
                double sc = scoreM7Legacy(c);
                if (!found || sc > bestScore) {
                    found = true;
                    bestScore = sc;
                    bestH = h;
                }
            }
            raw[i] = bestH;
            hasValid[i] = found;
        });

        return smoothAndMonotonize(raw, hasValid, tbl, 3);
    }

    /** Builds an apples-to-apples M7 baseline table sharing the exact same 3D physics grid. */
    public static TableData buildM7BaselineOnGrid(Params p, TableData grid) {
        TableData m7Tbl = new TableData();
        m7Tbl.kvMax = grid.kvMax; m7Tbl.dkv = grid.dkv; m7Tbl.hTau = grid.hTau;
        m7Tbl.theta0Deg = grid.theta0Deg; m7Tbl.thetaSlopeDeg = grid.thetaSlopeDeg;
        m7Tbl.cd = grid.cd;
        m7Tbl.launchZIn = grid.launchZIn; m7Tbl.marginIn = grid.marginIn;
        m7Tbl.dMin = grid.dMin; m7Tbl.dStep = grid.dStep; m7Tbl.nd = grid.nd;
        m7Tbl.vMin = grid.vMin; m7Tbl.vStep = grid.vStep; m7Tbl.nv = grid.nv;
        m7Tbl.hMin = grid.hMin; m7Tbl.hStep = grid.hStep; m7Tbl.nh = grid.nh;
        m7Tbl.initDerived();
        m7Tbl.rpmMin = grid.rpmMin; m7Tbl.rpmMax = grid.rpmMax;
        m7Tbl.tof = grid.tof; m7Tbl.entryDeg = grid.entryDeg;
        m7Tbl.hoodOpt = computeM7LegacyHoodOpt(p, m7Tbl);
        return m7Tbl;
    }

    public static TableData generateTable(Params p) {
        p.initDerived();
        TableData tbl = new TableData();
        tbl.kvMax = p.kvMax;
        tbl.dkv = p.dkv;
        tbl.hTau = p.hTau;
        tbl.theta0Deg = p.theta0Deg;
        tbl.thetaSlopeDeg = p.thetaSlopeDeg;
        tbl.cd = p.cd;
        tbl.launchZIn = p.launchZIn;
        tbl.marginIn = p.marginIn;

        tbl.dMin = D_MIN;
        tbl.dStep = D_STEP;
        tbl.nd = ND;
        tbl.vMin = V_MIN;
        tbl.vStep = V_STEP;
        tbl.nv = NV;
        tbl.hMin = H_MIN;
        tbl.hStep = H_STEP;
        tbl.nh = NH;
        tbl.initDerived();

        int total = ND * NV * NH;
        tbl.rpmMin = new float[total];
        tbl.rpmMax = new float[total];
        tbl.tof = new float[total];
        tbl.entryDeg = new float[total];

        IntStream.range(0, ND).parallel().forEach(i -> {
            double d = D_MIN + i * D_STEP;
            for (int j = 0; j < NV; j++) {
                double vRad = V_MIN + j * V_STEP;
                for (int k = 0; k < NH; k++) {
                    double hood = H_MIN + k * H_STEP;
                    CellResult cr = solveCell(d, vRad, hood, p);
                    int idx = tbl.idx(i, j, k);
                    tbl.rpmMin[idx] = cr.rpmMin;
                    tbl.rpmMax[idx] = cr.rpmMax;
                    tbl.tof[idx] = cr.tof;
                    tbl.entryDeg[idx] = cr.entryDeg;
                }
            }
        });

        tbl.hoodOpt = computeMessi7HoodOpt(p, tbl);
        return tbl;
    }

    public static void writeBinary(File file, TableData tbl) throws IOException {
        File parent = file.getParentFile();
        if (parent != null && !parent.exists() && !parent.mkdirs()) {
            throw new IOException("Cannot create directory: " + parent);
        }
        try (DataOutputStream dos = new DataOutputStream(new BufferedOutputStream(new FileOutputStream(file)))) {
            dos.writeInt(MAGIC);
            dos.writeInt(VERSION);
            dos.writeDouble(tbl.kvMax);
            dos.writeDouble(tbl.dkv);
            dos.writeDouble(tbl.hTau);
            dos.writeDouble(tbl.theta0Deg);
            dos.writeDouble(tbl.thetaSlopeDeg);
            dos.writeDouble(tbl.cd);
            dos.writeDouble(tbl.launchZIn);
            dos.writeDouble(tbl.marginIn);

            dos.writeDouble(tbl.dMin);
            dos.writeDouble(tbl.dStep);
            dos.writeInt(tbl.nd);
            dos.writeDouble(tbl.vMin);
            dos.writeDouble(tbl.vStep);
            dos.writeInt(tbl.nv);
            dos.writeDouble(tbl.hMin);
            dos.writeDouble(tbl.hStep);
            dos.writeInt(tbl.nh);

            for (int i = 0; i < tbl.nd; i++) dos.writeFloat(tbl.hoodOpt[i]);
            int n = tbl.nd * tbl.nv * tbl.nh;
            for (int i = 0; i < n; i++) dos.writeFloat(tbl.rpmMin[i]);
            for (int i = 0; i < n; i++) dos.writeFloat(tbl.rpmMax[i]);
            for (int i = 0; i < n; i++) dos.writeFloat(tbl.tof[i]);
            for (int i = 0; i < n; i++) dos.writeFloat(tbl.entryDeg[i]);
        }
    }

    public static TableData readBinary(File file) throws IOException {
        try (DataInputStream dis = new DataInputStream(new BufferedInputStream(new FileInputStream(file)))) {
            int magic = dis.readInt();
            int ver = dis.readInt();
            if (magic != MAGIC || ver != VERSION) {
                throw new IOException("Bad header: magic=0x" + Integer.toHexString(magic) + " ver=" + ver);
            }
            TableData tbl = new TableData();
            tbl.kvMax = dis.readDouble();
            tbl.dkv = dis.readDouble();
            tbl.hTau = dis.readDouble();
            tbl.theta0Deg = dis.readDouble();
            tbl.thetaSlopeDeg = dis.readDouble();
            tbl.cd = dis.readDouble();
            tbl.launchZIn = dis.readDouble();
            tbl.marginIn = dis.readDouble();

            tbl.dMin = dis.readDouble();
            tbl.dStep = dis.readDouble();
            tbl.nd = dis.readInt();
            tbl.vMin = dis.readDouble();
            tbl.vStep = dis.readDouble();
            tbl.nv = dis.readInt();
            tbl.hMin = dis.readDouble();
            tbl.hStep = dis.readDouble();
            tbl.nh = dis.readInt();
            tbl.initDerived();

            tbl.hoodOpt = new float[tbl.nd];
            for (int i = 0; i < tbl.nd; i++) tbl.hoodOpt[i] = dis.readFloat();

            int n = tbl.nd * tbl.nv * tbl.nh;
            tbl.rpmMin = new float[n];
            tbl.rpmMax = new float[n];
            tbl.tof = new float[n];
            tbl.entryDeg = new float[n];
            for (int i = 0; i < n; i++) tbl.rpmMin[i] = dis.readFloat();
            for (int i = 0; i < n; i++) tbl.rpmMax[i] = dis.readFloat();
            for (int i = 0; i < n; i++) tbl.tof[i] = dis.readFloat();
            for (int i = 0; i < n; i++) tbl.entryDeg[i] = dis.readFloat();
            return tbl;
        }
    }

    // Deterministic Mulberry32 + Box-Muller Gaussian triplets (Common Random Numbers, matching shot_sim.js)
    public static double[][] generateGaussianTriplets(int count, int seed) {
        int a = seed;
        double[][] out = new double[count][3];
        for (int i = 0; i < count; i++) {
            for (int j = 0; j < 3; j++) {
                a += 0x6D2B79F5;
                int t1 = (a ^ (a >>> 15)) * (1 | a);
                t1 = (t1 + ((t1 ^ (t1 >>> 7)) * (61 | t1))) ^ t1;
                double u1 = ((t1 ^ (t1 >>> 14)) & 0xFFFFFFFFL) / 4294967296.0;
                if (u1 < 1e-12) u1 = 1e-12;

                a += 0x6D2B79F5;
                int t2 = (a ^ (a >>> 15)) * (1 | a);
                t2 = (t2 + ((t2 ^ (t2 >>> 7)) * (61 | t2))) ^ t2;
                double u2 = ((t2 ^ (t2 >>> 14)) & 0xFFFFFFFFL) / 4294967296.0;

                out[i][j] = Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(2.0 * Math.PI * u2);
            }
        }
        return out;
    }

    /**
     * Evaluates a table's stationary {@code (hoodOpt, rpmMid)} curve across {@code d = 20..110"}
     * (step 2") using {@code nShots} Common Random Numbers Monte Carlo draws per distance.
     */
    public static McSummary evaluateTableMonteCarlo(TableData tbl, double sigmaRpm, double sigmaThetaDeg,
                                                    double sigmaDistIn, int nShots, int seed) {
        double[][] triplets = generateGaussianTriplets(nShots, seed);
        McSummary sum = new McSummary();
        sum.minHitPct = 100.0;
        sum.minHitDistIn = 20.0;

        double nearS = 0.0, midS = 0.0, farS = 0.0, allS = 0.0;
        int nearC = 0, midC = 0, farC = 0, allC = 0;
        double[] q = new double[4];

        for (int d = 20; d <= 110; d += 2) {
            double h = tbl.lookupHoodOpt(d);
            boolean ok = tbl.trilinear(d, 0.0, h, q);
            double rpmMid = ok ? 0.5 * (q[0] + q[1]) : Double.NaN;
            if (!ok || !Double.isFinite(h) || !Double.isFinite(rpmMid)) {
                sum.nanOrInfCount++;
                allC++;
                if (d <= 40) nearC++;
                else if (d <= 74) midC++;
                else farC++;
                sum.minHitPct = 0.0;
                sum.minHitDistIn = d;
                continue;
            }

            int hits = 0;
            for (int s = 0; s < nShots; s++) {
                double[] z = triplets[s];
                double rDraw = Math.max(200.0, rpmMid + z[0] * sigmaRpm);
                double thOff = z[1] * sigmaThetaDeg;
                double dDraw = Math.max(4.0, d + z[2] * sigmaDistIn);
                SimResult2D sim = simulate2D(dDraw, 0.0, h, rDraw, thOff, GEN_DT,
                        tbl.kvMax, tbl.dkv, tbl.hTau, tbl.theta0Deg, tbl.thetaSlopeDeg,
                        tbl.cd, tbl.launchZIn, tbl.zTargetIn, tbl.sinTilt, tbl.cosTilt);
                if (sim.crossed && Math.abs(sim.sMouthIn) <= SCORE_HALF_IN) {
                    hits++;
                }
            }
            double hr = 100.0 * hits / nShots;
            if (d <= 40) { nearS += hr; nearC++; }
            else if (d <= 74) { midS += hr; midC++; }
            else { farS += hr; farC++; }
            allS += hr;
            allC++;
            if (hr < sum.minHitPct) {
                sum.minHitPct = hr;
                sum.minHitDistIn = d;
            }
        }

        sum.nearAvgPct = nearC > 0 ? nearS / nearC : 0.0;
        sum.midAvgPct = midC > 0 ? midS / midC : 0.0;
        sum.farAvgPct = farC > 0 ? farS / farC : 0.0;
        sum.allAvgPct = allC > 0 ? allS / allC : 0.0;
        return sum;
    }

    private static Shot3DSolution solve3D(TableData tbl, double d, double vRad, double vTan) {
        Shot3DSolution sol = new Shot3DSolution();
        double dMax = tbl.dMin + (tbl.nd - 1) * tbl.dStep;
        double hMax = tbl.hMin + (tbl.nh - 1) * tbl.hStep;
        if (d < tbl.dMin || d > dMax) return sol;

        double hood0 = tbl.lookupHoodOpt(d);
        double[] seedBuf = new double[4];
        double rpmSeed = tbl.trilinear(d, 0.0, hood0, seedBuf) ? 0.5 * (seedBuf[0] + seedBuf[1]) : Double.NaN;

        if (trySolveHood3D(tbl, d, vRad, vTan, hood0, rpmSeed, sol)) {
            return sol;
        }
        double hBase = Math.round(hood0 * 200.0) / 200.0;
        double maxSpan = Math.max(hMax - hBase, hBase - tbl.hMin) + 0.005;
        for (double delta = 0.0; delta <= maxSpan + 1e-9; delta += 0.005) {
            double hFlat = hBase + delta;
            if (hFlat >= tbl.hMin - 1e-9 && hFlat <= hMax + 1e-9
                    && trySolveHood3D(tbl, d, vRad, vTan, Math.max(tbl.hMin, Math.min(hMax, hFlat)), rpmSeed, sol)) {
                return sol;
            }
            if (delta > 0.0) {
                double hSteep = hBase - delta;
                if (hSteep >= tbl.hMin - 1e-9 && hSteep <= hMax + 1e-9
                        && trySolveHood3D(tbl, d, vRad, vTan, Math.max(tbl.hMin, Math.min(hMax, hSteep)), rpmSeed, sol)) {
                    return sol;
                }
            }
        }
        sol.valid = false;
        return sol;
    }

    private static boolean trySolveHood3D(TableData tbl, double d, double vRad, double vTan,
                                          double hood, double rpmSeed, Shot3DSolution out) {
        double[] interp = new double[4];
        double kv = tbl.kv(hood);
        double cosTh = Math.cos(Math.toRadians(tbl.thetaDeg(hood)));
        if (cosTh <= 1e-6) return false;

        double vRadEff = vRad;
        if (Math.abs(vTan) > 1e-6 && Double.isFinite(rpmSeed)) {
            double hSeed = kv * rpmSeed * cosTh;
            if (Math.abs(vTan) >= hSeed) return false;
            double lead0 = Math.asin(-vTan / hSeed);
            vRadEff = vRad - hSeed * (1.0 - Math.cos(lead0));
        }

        double leadRad = 0.0;
        double rpm = 0.0;

        for (int it = 0; it < 3; it++) {
            if (!tbl.trilinear(d, vRadEff, hood, interp)) {
                return false;
            }
            rpm = 0.5 * (interp[0] + interp[1]);
            double hSpeed = kv * rpm * cosTh;
            if (Math.abs(vTan) > 0.75 * hSpeed) {
                return false;
            }
            leadRad = Math.asin(-vTan / hSpeed);
            vRadEff = vRad - hSpeed * (1.0 - Math.cos(leadRad));
        }

        if (!tbl.trilinear(d, vRadEff, hood, interp)) {
            return false;
        }
        rpm = 0.5 * (interp[0] + interp[1]);
        double hSpeed = kv * rpm * cosTh;
        if (Math.abs(vTan) > 0.75 * hSpeed) {
            return false;
        }
        leadRad = Math.asin(-vTan / hSpeed);
        vRadEff = vRad - hSpeed * (1.0 - Math.cos(leadRad));
        if (!tbl.trilinear(d, vRadEff, hood, interp)) {
            return false;
        }

        out.valid = true;
        out.hood = hood;
        out.rpm = 0.5 * (interp[0] + interp[1]);
        out.leadDeg = Math.toDegrees(leadRad);
        out.tof = interp[2];
        out.entryDeg = interp[3];
        out.vRadEff = vRadEff;
        return true;
    }

    private static void verifyHermiteAccuracy(TableData tbl) {
        double[] testD = {28.0, 48.0, 65.0, 85.0, 100.0};
        double[] testV = {-40.0, 0.0, 40.0};
        double maxRpmDiff = 0.0;
        for (double d : testD) {
            double h = tbl.lookupHoodOpt(d);
            for (double v : testV) {
                double[] q = new double[4];
                if (!tbl.trilinear(d, v, h, q)) continue;
                double rpmMid = 0.5 * (q[0] + q[1]);
                SimResult2D sGen = simulate2D(d, v, h, rpmMid, 0.0, GEN_DT,
                        tbl.kvMax, tbl.dkv, tbl.hTau, tbl.theta0Deg, tbl.thetaSlopeDeg,
                        tbl.cd, tbl.launchZIn, tbl.zTargetIn, tbl.sinTilt, tbl.cosTilt);
                SimResult2D sFine = simulate2D(d, v, h, rpmMid, 0.0, 0.0001,
                        tbl.kvMax, tbl.dkv, tbl.hTau, tbl.theta0Deg, tbl.thetaSlopeDeg,
                        tbl.cd, tbl.launchZIn, tbl.zTargetIn, tbl.sinTilt, tbl.cosTilt);
                SimResult2D sFinePlus = simulate2D(d, v, h, rpmMid + 1.0, 0.0, 0.0001,
                        tbl.kvMax, tbl.dkv, tbl.hTau, tbl.theta0Deg, tbl.thetaSlopeDeg,
                        tbl.cd, tbl.launchZIn, tbl.zTargetIn, tbl.sinTilt, tbl.cosTilt);
                if (sGen.crossed && sFine.crossed && sFinePlus.crossed) {
                    double dsPerRpm = Math.max(1e-4, Math.abs(sFinePlus.sMouthIn - sFine.sMouthIn));
                    double rpmDiff = Math.abs(sGen.sMouthIn - sFine.sMouthIn) / dsPerRpm;
                    if (rpmDiff > maxRpmDiff) maxRpmDiff = rpmDiff;
                }
            }
        }
        System.out.printf(Locale.US, "Check 0 (dt=0.020 Hermite vs dt=0.0001 truth): max_rpm_err = %.6f RPM%n", maxRpmDiff);
        if (maxRpmDiff >= 0.005) {
            throw new AssertionError("Hermite RK4 RPM error exceeded 0.005 RPM: " + maxRpmDiff);
        }
    }

    private static void runCheck1(TableData tbl) {
        List<int[]> candidates = new ArrayList<>();
        for (int i = 0; i < tbl.nd - 1; i++) {
            for (int j = 0; j < tbl.nv - 1; j++) {
                for (int k = 0; k < tbl.nh - 1; k++) {
                    boolean allOk = true;
                    for (int di = 0; di <= 1 && allOk; di++) {
                        for (int dj = 0; dj <= 1 && allOk; dj++) {
                            for (int dk = 0; dk <= 1 && allOk; dk++) {
                                if (!tbl.isCellValid(i + di, j + dj, k + dk)) allOk = false;
                            }
                        }
                    }
                    if (allOk) candidates.add(new int[]{i, j, k});
                }
            }
        }
        if (candidates.size() < 200) {
            throw new AssertionError("Too few valid interior cells for Check 1: " + candidates.size());
        }

        int nTest = 200;
        double[] errs = new double[nTest];
        double[] interp4 = new double[4];
        double sum = 0.0;
        double maxErr = 0.0;
        double maxTofErr = 0.0;

        for (int m = 0; m < nTest; m++) {
            int idx = (int) ((long) m * candidates.size() / nTest);
            int[] c = candidates.get(idx);
            double d = tbl.dMin + (c[0] + 0.5) * tbl.dStep;
            double v = tbl.vMin + (c[1] + 0.5) * tbl.vStep;
            double h = tbl.hMin + (c[2] + 0.5) * tbl.hStep;

            if (!tbl.trilinear(d, v, h, interp4)) {
                throw new AssertionError("Trilinear failed on valid interior cell");
            }
            double rpmMid = 0.5 * (interp4[0] + interp4[1]);
            double tofInterp = interp4[2];

            SimResult2D truth = simulate2D(d, v, h, rpmMid, 0.0, TRUTH_DT,
                    tbl.kvMax, tbl.dkv, tbl.hTau, tbl.theta0Deg, tbl.thetaSlopeDeg,
                    tbl.cd, tbl.launchZIn, tbl.zTargetIn, tbl.sinTilt, tbl.cosTilt);
            if (!truth.crossed) {
                throw new AssertionError(String.format(Locale.US,
                        "Truth 2D did not cross at d=%.1f v=%.1f h=%.2f rpm=%.1f", d, v, h, rpmMid));
            }
            double errS = Math.abs(truth.sMouthIn);
            double errT = Math.abs(truth.tofS - tofInterp) * 1000.0;
            errs[m] = errS;
            sum += errS;
            if (errS > maxErr) maxErr = errS;
            if (errT > maxTofErr) maxTofErr = errT;
        }

        double[] sorted = errs.clone();
        Arrays.sort(sorted);
        double p95 = sorted[(int) Math.floor(0.95 * (nTest - 1))];
        double mean = sum / nTest;

        System.out.printf(Locale.US,
                "Check 1 (200 interior half-cells, dt=0.001 2D truth): valid_interior=%d, |err_s| mean=%.4f in, p95=%.4f in, max=%.4f in (max_tof_err=%.2f ms)%n",
                candidates.size(), mean, p95, maxErr, maxTofErr);
        if (maxErr >= 0.5) {
            throw new AssertionError("Check 1 failed: max |err_s| = " + maxErr + " >= 0.5 in");
        }
    }

    private static void runCheck2(TableData tbl) {
        double[][] cases = {
                {28.0, 0.0, 0.0, 1.0},
                {36.0, 0.0, 0.0, 1.0},
                {48.0, 0.0, 0.0, 1.0},
                {65.0, 0.0, 0.0, 1.0},
                {85.0, 0.0, 0.0, 1.0},
                {100.0, 0.0, 0.0, 1.0},
                {36.0, -35.0, 0.0, 1.0},
                {48.0, 35.0, 0.0, 1.0},
                {48.0, -35.0, 0.0, 1.0},
                {65.0, 60.0, 0.0, 1.0},
                {65.0, -25.0, 0.0, 1.0},
                {85.0, 60.0, 0.0, 1.0},
                {100.0, 50.0, 0.0, 1.0},
                {28.0, 0.0, 35.0, 1.0},
                {36.0, 0.0, -45.0, 1.0},
                {48.0, 0.0, 50.0, 1.0},
                {65.0, 0.0, -60.0, 1.0},
                {85.0, 0.0, 60.0, 1.0},
                {100.0, 0.0, -50.0, 1.0},
                {48.0, 40.0, 40.0, 1.0},
                {65.0, 40.0, 40.0, 1.0},
                {85.0, 60.0, 60.0, 1.0},
                {100.0, 40.0, 40.0, 1.0},
        };

        double maxErrS = 0.0;
        double maxErrY = 0.0;
        int validCount = 0;
        boolean defaultFitA = Math.abs(tbl.kvMax - 0.218962) < 1e-6
                && Math.abs(tbl.dkv - 0.062925) < 1e-6
                && Math.abs(tbl.hTau - 10.0) < 1e-4
                && Math.abs(tbl.theta0Deg - 79.88) < 1e-4
                && Math.abs(tbl.thetaSlopeDeg + 30.03) < 1e-4;

        for (double[] tc : cases) {
            double d = tc[0], vRad = tc[1], vTan = tc[2];
            Shot3DSolution sol = solve3D(tbl, d, vRad, vTan);
            if (!sol.valid) {
                if (defaultFitA) {
                    throw new AssertionError(String.format(Locale.US,
                            "Check 2 expected valid for (d=%.0f, vR=%.0f, vT=%.0f), got valid=false", d, vRad, vTan));
                }
                continue;
            }
            SimResult3D truth = simulate3D(d, vRad, vTan, sol.hood, sol.rpm, Math.toRadians(sol.leadDeg),
                    TRUTH_DT, tbl);
            if (!truth.crossed) {
                throw new AssertionError(String.format(Locale.US,
                        "Check 2 3D truth missed plane at (d=%.0f, vR=%.0f, vT=%.0f)", d, vRad, vTan));
            }
            double errS = Math.abs(truth.sMouthIn);
            double errY = Math.abs(truth.yCrossIn);
            if (errS > maxErrS) maxErrS = errS;
            if (errY > maxErrY) maxErrY = errY;
            validCount++;
            if (errS >= 0.5 || errY >= 0.2) {
                throw new AssertionError(String.format(Locale.US,
                        "Check 2 accuracy failed at (%.0f, %.0f, %.0f): |err_s|=%.4f, |err_y|=%.4f",
                        d, vRad, vTan, errS, errY));
            }
        }
        if (validCount < 12) {
            throw new AssertionError("Check 2 too few valid 3D SOTM cases: " + validCount);
        }
        System.out.printf(Locale.US,
                "Check 2 (3D Shoot-on-the-Move, %d/%d valid cases): max |err_s| = %.4f in, max |err_y| = %.4f in%n",
                validCount, cases.length, maxErrS, maxErrY);
    }

    private static void printUsage() {
        System.out.println("Messi7TableGen -- 3-error robust 3D RK4 shot lookup table generator (M7ST v1)");
        System.out.println("Usage: java org.firstinspires.ftc.teamcode.aim.Messi7TableGen [options]");
        System.out.println("  --out <path>           Output .bin path (default: messi7_shot_table.bin)");
        System.out.println("  --sigma-rpm <rpm>      1-sigma flywheel RPM noise (default: 25.0)");
        System.out.println("  --sigma-theta <deg>    1-sigma launch elevation uncertainty (default: 1.5)");
        System.out.println("  --sigma-dist <in>      1-sigma radial pose distance uncertainty (default: 2.0)");
        System.out.println("  --kv-max <in/s/rpm>    Asymptotic exit-speed gain kvMax (default: 0.218962)");
        System.out.println("  --dkv <in/s/rpm>       Hood exit-speed drop dkv (default: 0.062925)");
        System.out.println("  --h-tau <unit>         Hood efficiency decay constant hTau (default: 10.0)");
        System.out.println("  --theta0 <deg>         Launch angle at hood=0 (default: 79.88)");
        System.out.println("  --theta-slope <deg/h>  Launch angle slope per hood unit (<0; default: -30.03)");
        System.out.println("  --cd <1/m>             Quadratic air drag c_d = 0.5*rho*Cd*A/m (default: 0.020)");
        System.out.println("  --z0 <in>              Launch height above floor (default: 10.0)");
        System.out.println("  --margin <in>          Ball radius + safety margin (default: 2.0)");
        System.out.println("  --compare-m7           Run Monte Carlo A/B comparison against legacy M7 baseline");
        System.out.println("  --help, -h             Show this help message");
    }

    public static Params parseArgs(String[] args) {
        Params p = new Params();
        for (int i = 0; i < args.length; i++) {
            String k = args[i];
            if ("--help".equals(k) || "-h".equals(k)) {
                printUsage();
                return null;
            }
            if ("--compare-m7".equals(k)) {
                p.compareM7 = true;
                continue;
            }
            if (i + 1 >= args.length) {
                throw new IllegalArgumentException("Missing value for argument: " + k);
            }
            String v = args[++i];
            switch (k) {
                case "--out": p.outPath = v; break;
                case "--m7-path": p.m7Path = v; break;
                case "--sigma-rpm": p.sigmaRpm = Double.parseDouble(v); break;
                case "--sigma-theta": p.sigmaThetaDeg = Double.parseDouble(v); break;
                case "--sigma-dist": p.sigmaDistIn = Double.parseDouble(v); break;
                case "--kv-max":
                case "--kvMax": p.kvMax = Double.parseDouble(v); break;
                case "--dkv": p.dkv = Double.parseDouble(v); break;
                case "--h-tau":
                case "--hTau": p.hTau = Double.parseDouble(v); break;
                case "--theta0": p.theta0Deg = Double.parseDouble(v); break;
                case "--theta-slope":
                case "--thetaSlope": p.thetaSlopeDeg = Double.parseDouble(v); break;
                case "--cd": p.cd = Double.parseDouble(v); break;
                case "--z0": p.launchZIn = Double.parseDouble(v); break;
                case "--margin": p.marginIn = Double.parseDouble(v); break;
                default:
                    throw new IllegalArgumentException("Unknown argument: " + k);
            }
        }
        p.initDerived();
        return p;
    }

    public static void main(String[] args) throws Exception {
        Params p = parseArgs(args);
        if (p == null) return;

        long t0 = System.nanoTime();
        TableData tbl = generateTable(p);
        long t1 = System.nanoTime();
        double genSec = (t1 - t0) / 1e9;

        File outFile = new File(p.outPath).getAbsoluteFile();
        writeBinary(outFile, tbl);

        TableData loaded = readBinary(outFile);

        int totalCells = loaded.nd * loaded.nv * loaded.nh;
        int validCells = 0;
        for (int idx = 0; idx < totalCells; idx++) {
            if (Float.isFinite(loaded.rpmMin[idx])) validCells++;
        }

        System.out.printf(Locale.US,
                "Messi7TableGen: wrote %s (%d bytes) in %.3f s [sigma=(%.1f RPM, %.2f deg, %.2f in)]%n",
                outFile.getAbsolutePath(), outFile.length(), genSec,
                p.sigmaRpm, p.sigmaThetaDeg, p.sigmaDistIn);
        System.out.printf(Locale.US,
                "Grid %dx%dx%d = %d cells, valid = %d (%.1f%%); hoodOpt d=%.0f -> %.3f .. d=%.0f -> %.3f%n",
                loaded.nd, loaded.nv, loaded.nh, totalCells, validCells, 100.0 * validCells / totalCells,
                loaded.dMin, loaded.hoodOpt[0],
                loaded.dMin + (loaded.nd - 1) * loaded.dStep, loaded.hoodOpt[loaded.nd - 1]);

        for (int i = 1; i < loaded.nd; i++) {
            if (loaded.hoodOpt[i] < loaded.hoodOpt[i - 1] - 1e-6f) {
                throw new AssertionError("hoodOpt not monotonic at i=" + i);
            }
        }

        verifyHermiteAccuracy(loaded);
        runCheck1(loaded);
        runCheck2(loaded);

        if (p.compareM7) {
            TableData m7Tbl = null;
            String m7Source = "rebuilt M7 baseline";
            File m7File = (p.m7Path != null && !p.m7Path.isEmpty())
                    ? new File(p.m7Path)
                    : new File(outFile.getParentFile(), "m7_shot_table.bin");
            if (m7File.isFile()) {
                TableData cand = readBinary(m7File);
                boolean samePhys = Double.compare(cand.kvMax, loaded.kvMax) == 0
                        && Double.compare(cand.dkv, loaded.dkv) == 0
                        && Double.compare(cand.hTau, loaded.hTau) == 0
                        && Double.compare(cand.theta0Deg, loaded.theta0Deg) == 0
                        && Double.compare(cand.thetaSlopeDeg, loaded.thetaSlopeDeg) == 0
                        && Double.compare(cand.cd, loaded.cd) == 0
                        && Double.compare(cand.launchZIn, loaded.launchZIn) == 0
                        && Double.compare(cand.marginIn, loaded.marginIn) == 0;
                if (samePhys) {
                    m7Tbl = cand;
                    m7Source = "on-disk " + m7File.getName();
                }
            }
            if (m7Tbl == null) {
                m7Tbl = buildM7BaselineOnGrid(p, loaded);
            }

            McSummary m7Match = evaluateTableMonteCarlo(m7Tbl, p.sigmaRpm, p.sigmaThetaDeg, p.sigmaDistIn, 200, 2557717);
            McSummary meMatch = evaluateTableMonteCarlo(loaded, p.sigmaRpm, p.sigmaThetaDeg, p.sigmaDistIn, 200, 2557717);
            System.out.printf(Locale.US,
                    "MC Match (±%.0f RPM, ±%.1f deg, ±%.1f in, 200 shots/dist, vs %s):%n"
                            + "  M7     : all=%.2f%%  near=%.2f%%  mid=%.2f%%  far=%.2f%%  min=%.1f%%@%.0f\"%n"
                            + "  Messi7 : all=%.2f%%  near=%.2f%%  mid=%.2f%%  far=%.2f%%  min=%.1f%%@%.0f\"  (delta all=%+.2f%%, mid=%+.2f%%)%n",
                    p.sigmaRpm, p.sigmaThetaDeg, p.sigmaDistIn, m7Source,
                    m7Match.allAvgPct, m7Match.nearAvgPct, m7Match.midAvgPct, m7Match.farAvgPct, m7Match.minHitPct, m7Match.minHitDistIn,
                    meMatch.allAvgPct, meMatch.nearAvgPct, meMatch.midAvgPct, meMatch.farAvgPct, meMatch.minHitPct, meMatch.minHitDistIn,
                    meMatch.allAvgPct - m7Match.allAvgPct, meMatch.midAvgPct - m7Match.midAvgPct);

            McSummary m7Harsh = evaluateTableMonteCarlo(m7Tbl, 40.0, 2.5, 3.0, 200, 2557717);
            McSummary meHarsh = evaluateTableMonteCarlo(loaded, 40.0, 2.5, 3.0, 200, 2557717);
            System.out.printf(Locale.US,
                    "MC Harsh (±40 RPM, ±2.5 deg, ±3.0 in, 200 shots/dist, vs %s):%n"
                            + "  M7     : all=%.2f%%  near=%.2f%%  mid=%.2f%%  far=%.2f%%  min=%.1f%%@%.0f\"%n"
                            + "  Messi7 : all=%.2f%%  near=%.2f%%  mid=%.2f%%  far=%.2f%%  min=%.1f%%@%.0f\"  (delta all=%+.2f%%, mid=%+.2f%%)%n",
                    m7Source,
                    m7Harsh.allAvgPct, m7Harsh.nearAvgPct, m7Harsh.midAvgPct, m7Harsh.farAvgPct, m7Harsh.minHitPct, m7Harsh.minHitDistIn,
                    meHarsh.allAvgPct, meHarsh.nearAvgPct, meHarsh.midAvgPct, meHarsh.farAvgPct, meHarsh.minHitPct, meHarsh.minHitDistIn,
                    meHarsh.allAvgPct - m7Harsh.allAvgPct, meHarsh.midAvgPct - m7Harsh.midAvgPct);
        }

        System.out.println("ALL MESSI7 TABLE CHECKS PASSED.");
    }
}
