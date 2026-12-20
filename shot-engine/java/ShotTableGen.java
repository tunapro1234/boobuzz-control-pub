package shot_table_gen;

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
 * Offline M7 3D shot lookup table generator and 3D RK4 self-validator.
 *
 * Grid axes:
 *   d     in [20.0 .. 110.0] in,   step 1.0 in   (ND = 91)
 *   v_rad in [-110.0 .. +80.0] in/s, step 10.0 in/s (NV = 20, + = toward goal)
 *   hood  in [0.10 .. 0.78],       step 0.04     (NH = 18)
 */
public final class ShotTableGen {
    private ShotTableGen() { }

    public static final int MAGIC = 0x4D375354; // "M7ST"
    public static final int VERSION = 1;

    public static final double IN_TO_M = 0.0254;
    public static final double M_TO_IN = 1.0 / IN_TO_M;
    public static final double G_MPS2 = 9.81;

    // Grid specification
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
    public static final double MIN_RPM = 600.0;
    public static final double MAX_RPM = 3000.0;
    public static final double MIN_ENTRY_DEG = -55.0;
    public static final double MAX_ENTRY_DEG = 10.0;

    // RK4 settings
    private static final double GEN_DT = 0.020;
    private static final double TRUTH_DT = 0.001;
    private static final double MAX_FLIGHT_TIME_S = 5.0;
    private static final double COARSE_RPM_STEP = 25.0;
    private static final int BISECT_ITERS = 24;

    // hoodOpt penalty constants (matching ShotPhysics.java)
    private static final double TARGET_ENTRY_DEG = -10.0;
    private static final double PREFERRED_MAX_RPM = 1950.0;
    private static final double HOOD_OPT_SCAN_STEP = 0.005;

    static final class Params {
        double kvMax = 0.1572;
        double dkv = 0.0;
        double hTau = 0.01634;
        double theta0Deg = 82.80;
        double thetaSlopeDeg = -33.65;
        double cd = 0.020;
        double launchZIn = 10.0;
        double marginIn = 2.0;
        String outPath = "../../TeamCode/src/main/resources/m7_shot_table.bin";

        double sinTilt;
        double cosTilt;
        double zTargetIn;
        double halfSpanIn;

        void initDerived() {
            double tiltRad = Math.toRadians(HIVE_TILT_DEG);
            sinTilt = Math.sin(tiltRad);
            cosTilt = Math.cos(tiltRad);
            zTargetIn = MOUTH_BOTTOM_Z_IN + 0.5 * MOUTH_APEX_IN * cosTilt;
            halfSpanIn = Math.max(0.5, 0.5 * MOUTH_APEX_IN - Math.max(0.0, marginIn));
        }

        double kv(double hood) {
            return kvMax - dkv * Math.exp(-hood / hTau);
        }

        double thetaDeg(double hood) {
            return theta0Deg + thetaSlopeDeg * hood;
        }
    }

    static final class SimResult2D {
        boolean crossed;
        double sMouthIn;
        double tofS;
        double entryDeg;
        double xCrossM;
        double vxCrossMps;
        double vzCrossMps;
    }

    static final class SimResult3D {
        boolean crossed;
        double sMouthIn;
        double yCrossIn;
        double tofS;
        double entryDeg;
        double xCrossM;
    }

    static final class CellResult {
        float rpmMin = Float.NaN;
        float rpmMax = Float.NaN;
        float tof = Float.NaN;
        float entryDeg = Float.NaN;
    }

    static final class TableData {
        double kvMax, dkv, hTau, theta0Deg, thetaSlopeDeg, cd, launchZIn, marginIn;
        double dMin, dStep;
        int nd;
        double vMin, vStep;
        int nv;
        double hMin, hStep;
        int nh;
        float[] hoodOpt;
        float[] rpmMin;
        float[] rpmMax;
        float[] tof;
        float[] entryDeg;

        double sinTilt;
        double cosTilt;
        double zTargetIn;
        double halfSpanIn;

        void initDerived() {
            double tiltRad = Math.toRadians(HIVE_TILT_DEG);
            sinTilt = Math.sin(tiltRad);
            cosTilt = Math.cos(tiltRad);
            zTargetIn = MOUTH_BOTTOM_Z_IN + 0.5 * MOUTH_APEX_IN * cosTilt;
            halfSpanIn = Math.max(0.5, 0.5 * MOUTH_APEX_IN - Math.max(0.0, marginIn));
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

        boolean isCellValid(int i, int j, int k) {
            int idx = idx(i, j, k);
            return Float.isFinite(rpmMin[idx]) && Float.isFinite(rpmMax[idx])
                    && Float.isFinite(tof[idx]) && Float.isFinite(entryDeg[idx]);
        }

        double lookupHoodOpt(double d) {
            if (d <= dMin) return hoodOpt[0];
            double dMax = dMin + (nd - 1) * dStep;
            if (d >= dMax) return hoodOpt[nd - 1];
            double u = (d - dMin) / dStep;
            int i0 = Math.min(nd - 2, Math.max(0, (int) Math.floor(u)));
            double f = u - i0;
            return hoodOpt[i0] + f * (hoodOpt[i0 + 1] - hoodOpt[i0]);
        }

        boolean trilinear(double d, double vRad, double hood, double[] out4) {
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

    private static SimResult2D simulate2D(double dIn, double vRadInPerS, double hood, double rpm,
                                          double dt, double kvMax, double dkv, double hTau,
                                          double theta0Deg, double thetaSlopeDeg, double cd,
                                          double launchZIn, double zTargetIn, double sinTilt, double cosTilt) {
        SimResult2D res = new SimResult2D();
        double kv = kvMax - dkv * Math.exp(-hood / hTau);
        double v0 = kv * rpm * IN_TO_M;
        double th = Math.toRadians(theta0Deg + thetaSlopeDeg * hood);
        double vx = v0 * Math.cos(th) + vRadInPerS * IN_TO_M;
        double vz = v0 * Math.sin(th);
        double x = 0.0;
        double z = launchZIn * IN_TO_M;

        double dM = dIn * IN_TO_M;
        double zTargetM = zTargetIn * IN_TO_M;
        double t = 0.0;

        int maxSteps = (int) Math.ceil(MAX_FLIGHT_TIME_S / dt);
        for (int step = 0; step < maxSteps; step++) {
            double sp0 = Math.hypot(vx, vz);
            double ax0 = -cd * sp0 * vx;
            double az0 = -G_MPS2 - cd * sp0 * vz;

            double x1 = x + 0.5 * dt * vx;
            double z1 = z + 0.5 * dt * vz;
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

                if (xc > 0.0 && (-vxc * cosTilt + vzc * sinTilt) < 0.0) {
                    res.crossed = true;
                    res.xCrossM = xc;
                    res.sMouthIn = ((xc - dM) * sinTilt + (zc - zTargetM) * cosTilt) * M_TO_IN;
                    res.tofS = t + tau * dt;
                    res.vxCrossMps = vxc;
                    res.vzCrossMps = vzc;
                    res.entryDeg = Math.toDegrees(Math.atan2(vzc, vxc));
                    return res;
                }
            }

            x = nx;
            z = nz;
            vx = nvx;
            vz = nvz;
            t += dt;

            if (z < 0.0 && vz < 0.0) break;
            if (x > dM + 3.0 && f1 < 0.0) break;
        }
        return res;
    }

    private static SimResult3D simulate3D(double dIn, double vRadInPerS, double vTanInPerS,
                                          double hood, double rpm, double leadRad,
                                          double dt, TableData tbl) {
        SimResult3D res = new SimResult3D();
        double kv = tbl.kv(hood);
        double v0 = kv * rpm * IN_TO_M;
        double th = Math.toRadians(tbl.thetaDeg(hood));
        double hSpeed = v0 * Math.cos(th);

        double vx = hSpeed * Math.cos(leadRad) + vRadInPerS * IN_TO_M;
        double vy = hSpeed * Math.sin(leadRad) + vTanInPerS * IN_TO_M;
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
            SimResult2D r = simulate2D(dIn, vRadInPerS, hood, mid, GEN_DT,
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

    private static CellResult solveCell(double dIn, double vRadInPerS, double hood, Params p) {
        CellResult out = new CellResult();

        double loTarget = -p.halfSpanIn;
        double hiTarget = +p.halfSpanIn;

        double prevRpm = MIN_RPM;
        SimResult2D prevSim = simulate2D(dIn, vRadInPerS, hood, prevRpm, GEN_DT,
                p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);
        // At MIN_RPM, must not already be above loTarget
        if (prevSim.crossed && prevSim.sMouthIn > loTarget) {
            return out;
        }

        double minBracketLo = Double.NaN, minBracketHi = Double.NaN;
        double maxBracketLo = Double.NaN, maxBracketHi = Double.NaN;

        int steps = (int) Math.round((MAX_RPM - MIN_RPM) / COARSE_RPM_STEP);
        for (int s = 1; s <= steps; s++) {
            double rpm = (s == steps) ? MAX_RPM : (MIN_RPM + s * COARSE_RPM_STEP);
            SimResult2D curSim = simulate2D(dIn, vRadInPerS, hood, rpm, GEN_DT,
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
        SimResult2D simMin = simulate2D(dIn, vRadInPerS, hood, rpmMin, GEN_DT,
                p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);
        SimResult2D simMid = simulate2D(dIn, vRadInPerS, hood, rpmMid, GEN_DT,
                p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd,
                p.launchZIn, p.zTargetIn, p.sinTilt, p.cosTilt);
        SimResult2D simMax = simulate2D(dIn, vRadInPerS, hood, rpmMax, GEN_DT,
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

    private static double scoreStationary(CellResult c) {
        double rpmMid = 0.5 * (c.rpmMin + c.rpmMax);
        double tol = 0.5 * (c.rpmMax - c.rpmMin);
        double dEnt = c.entryDeg - TARGET_ENTRY_DEG;
        double entryPen = 0.008 * dEnt * dEnt;
        double ascPen = c.entryDeg > 0.0 ? (0.06 * c.entryDeg * c.entryDeg) : 0.0;
        double rpmPen = 0.03 * Math.max(0.0, rpmMid - 1100.0);
        if (rpmMid > PREFERRED_MAX_RPM) {
            rpmPen += 200.0 + 0.5 * (rpmMid - PREFERRED_MAX_RPM);
        }
        return tol - entryPen - ascPen - rpmPen;
    }

    private static float[] computeHoodOpt(Params p, TableData tbl) {
        double hMax = H_MIN + (NH - 1) * H_STEP;
        int nScan = (int) Math.round((hMax - H_MIN) / HOOD_OPT_SCAN_STEP) + 1;
        double[] raw = new double[ND];
        boolean[] hasValid = new boolean[ND];

        IntStream.range(0, ND).parallel().forEach(i -> {
            double d = D_MIN + i * D_STEP;
            double bestScore = -1e18;
            double bestH = H_MIN;
            boolean found = false;
            for (int m = 0; m < nScan; m++) {
                double h = Math.min(hMax, H_MIN + m * HOOD_OPT_SCAN_STEP);
                CellResult c = solveCell(d, 0.0, h, p);
                if (!Float.isFinite(c.rpmMin)) continue;
                // Ensure the 3D grid interpolation at (d, 0, h) is also valid
                double[] probe = new double[4];
                if (!tbl.trilinear(d, 0.0, h, probe)) continue;
                double sc = scoreStationary(c);
                if (!found || sc > bestScore) {
                    found = true;
                    bestScore = sc;
                    bestH = h;
                }
            }
            raw[i] = bestH;
            hasValid[i] = found;
        });

        // Fill any invalid edge distances by nearest valid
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

        // Moving average smoothing (radius 3) then isotonic regression (PAVA) for strict monotonicity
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

        // Pool Adjacent Violators Algorithm (non-decreasing)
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
                // Ensure validity at (d, 0, val) if possible; otherwise nudge toward raw[idx]
                double d = D_MIN + idx * D_STEP;
                double chosen = val;
                if (hasValid[idx] && !tbl.trilinear(d, 0.0, chosen, probe)) {
                    chosen = raw[idx];
                }
                if (idx > 0 && chosen < out[idx - 1]) chosen = out[idx - 1];
                out[idx] = (float) chosen;
                idx++;
            }
        }
        return out;
    }

    private static TableData generateTable(Params p) {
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

        tbl.hoodOpt = computeHoodOpt(p, tbl);
        return tbl;
    }

    private static void writeBinary(File file, TableData tbl) throws IOException {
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

    private static TableData readBinary(File file) throws IOException {
        try (DataInputStream dis = new DataInputStream(new BufferedInputStream(new FileInputStream(file)))) {
            int magic = dis.readInt();
            int ver = dis.readInt();
            if (magic != MAGIC || ver != VERSION) {
                throw new IOException("Bad header: magic=" + Integer.toHexString(magic) + " ver=" + ver);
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
        // Fallback: search outward from hoodOpt on clean 0.005-grid steps (includes all exact h_k planes)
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
            double sinLead = -vTan / hSpeed;
            leadRad = Math.asin(sinLead);
            vRadEff = vRad - hSpeed * (1.0 - Math.cos(leadRad));
        }

        // Final consistency check at converged vRadEff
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
                SimResult2D sGen = simulate2D(d, v, h, rpmMid, GEN_DT,
                        tbl.kvMax, tbl.dkv, tbl.hTau, tbl.theta0Deg, tbl.thetaSlopeDeg, tbl.cd,
                        tbl.launchZIn, tbl.zTargetIn, tbl.sinTilt, tbl.cosTilt);
                SimResult2D sFine = simulate2D(d, v, h, rpmMid, 0.0001,
                        tbl.kvMax, tbl.dkv, tbl.hTau, tbl.theta0Deg, tbl.thetaSlopeDeg, tbl.cd,
                        tbl.launchZIn, tbl.zTargetIn, tbl.sinTilt, tbl.cosTilt);
                // Convert s_mouth discrepancy via local d(rpm)/ds
                SimResult2D sFinePlus = simulate2D(d, v, h, rpmMid + 1.0, 0.0001,
                        tbl.kvMax, tbl.dkv, tbl.hTau, tbl.theta0Deg, tbl.thetaSlopeDeg, tbl.cd,
                        tbl.launchZIn, tbl.zTargetIn, tbl.sinTilt, tbl.cosTilt);
                if (sGen.crossed && sFine.crossed && sFinePlus.crossed) {
                    double dsPerRpm = Math.max(1e-4, Math.abs(sFinePlus.sMouthIn - sFine.sMouthIn));
                    double rpmDiff = Math.abs(sGen.sMouthIn - sFine.sMouthIn) / dsPerRpm;
                    if (rpmDiff > maxRpmDiff) maxRpmDiff = rpmDiff;
                }
            }
        }
        System.out.printf(Locale.US, "Check 0 (dt=0.020 Hermite vs dt=0.0001 truth): max_rpm_err = %.6f RPM%n", maxRpmDiff);
        if (maxRpmDiff >= 0.0025) {
            throw new AssertionError("Hermite RK4 RPM error exceeded 0.0025 RPM: " + maxRpmDiff);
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
        double[] tofErrs = new double[nTest];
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

            SimResult2D truth = simulate2D(d, v, h, rpmMid, TRUTH_DT,
                    tbl.kvMax, tbl.dkv, tbl.hTau, tbl.theta0Deg, tbl.thetaSlopeDeg, tbl.cd,
                    tbl.launchZIn, tbl.zTargetIn, tbl.sinTilt, tbl.cosTilt);
            if (!truth.crossed) {
                throw new AssertionError(String.format(Locale.US,
                        "Truth 2D did not cross at d=%.1f v=%.1f h=%.2f rpm=%.1f", d, v, h, rpmMid));
            }
            double errS = Math.abs(truth.sMouthIn);
            double errT = Math.abs(truth.tofS - tofInterp) * 1000.0;
            errs[m] = errS;
            tofErrs[m] = errT;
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
                // Stationary baseline across d = 28, 36, 48, 65, 85, 100
                {28.0, 0.0, 0.0, 1.0},
                {36.0, 0.0, 0.0, 1.0},
                {48.0, 0.0, 0.0, 1.0},
                {65.0, 0.0, 0.0, 1.0},
                {85.0, 0.0, 0.0, 1.0},
                {100.0, 0.0, 0.0, 1.0},
                // Pure radial (within physical [-55, +10] entry envelope)
                {36.0, -35.0, 0.0, 1.0},
                {48.0, 35.0, 0.0, 1.0},
                {48.0, -35.0, 0.0, 1.0},
                {65.0, 60.0, 0.0, 1.0},
                {65.0, -25.0, 0.0, 1.0},
                {85.0, 60.0, 0.0, 1.0},
                {100.0, 50.0, 0.0, 1.0},
                // Pure strafe (including close-range flatter-hood fallback)
                {28.0, 0.0, 35.0, 1.0},
                {36.0, 0.0, -45.0, 1.0},
                {48.0, 0.0, 50.0, 1.0},
                {65.0, 0.0, -60.0, 1.0},
                {85.0, 0.0, 60.0, 1.0},
                {100.0, 0.0, -50.0, 1.0},
                // Oblique cases
                {28.0, -20.0, 40.0, 1.0},
                {36.0, -30.0, 40.0, 1.0},
                {48.0, 40.0, 40.0, 1.0},
                {65.0, 40.0, 40.0, 1.0},
                {65.0, 60.0, 60.0, 1.0},
                {85.0, 60.0, 60.0, 1.0},
                {85.0, 70.0, 70.0, 1.0},
                {100.0, 40.0, 40.0, 1.0},
                {100.0, 70.0, 70.0, 1.0},
                // Edge / Out-of-envelope cases (must either pass 3D truth or cleanly return valid=false)
                {28.0, 0.0, 55.0, 1.0},
                {28.0, 0.0, 65.0, 0.0},
                {48.0, -60.0, 60.0, 0.0},
                {85.0, -70.0, 70.0, 0.0},
                {100.0, -90.0, 80.0, 0.0},
        };

        double maxErrS = 0.0;
        double maxErrY = 0.0;
        int validCount = 0;
        int invalidCount = 0;

        for (double[] tc : cases) {
            double d = tc[0];
            double vRad = tc[1];
            double vTan = tc[2];
            boolean expectValid = tc[3] > 0.5;

            Shot3DSolution sol = solve3D(tbl, d, vRad, vTan);
            if (!expectValid) {
                if (sol.valid) {
                    throw new AssertionError(String.format(Locale.US,
                            "Check 2 expected invalid for (d=%.0f, vR=%.0f, vT=%.0f), got valid (hood=%.3f rpm=%.1f)",
                            d, vRad, vTan, sol.hood, sol.rpm));
                }
                invalidCount++;
                System.out.printf(Locale.US, "  [OOB OK] d=%5.1f vR=%+6.1f vT=%+6.1f -> valid=false%n", d, vRad, vTan);
                continue;
            }
            if (!sol.valid) {
                throw new AssertionError(String.format(Locale.US,
                        "Check 2 expected valid for (d=%.0f, vR=%.0f, vT=%.0f), got valid=false", d, vRad, vTan));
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

            double hoodOpt = tbl.lookupHoodOpt(d);
            String note = Math.abs(sol.hood - hoodOpt) > 1e-4 ? String.format(Locale.US, " [fallback from %.3f]", hoodOpt) : "";
            System.out.printf(Locale.US,
                    "  [OK] d=%5.1f vR=%+6.1f vT=%+6.1f -> hood=%.3f rpm=%6.1f lead=%+6.2f deg | err_s=%+.4f in, err_y=%+.4f in%s%n",
                    d, vRad, vTan, sol.hood, sol.rpm, sol.leadDeg, truth.sMouthIn, truth.yCrossIn, note);

            if (errS >= 0.5 || errY >= 0.2) {
                throw new AssertionError(String.format(Locale.US,
                        "Check 2 accuracy failed at (%.0f, %.0f, %.0f): |err_s|=%.4f, |err_y|=%.4f",
                        d, vRad, vTan, errS, errY));
            }
        }
        System.out.printf(Locale.US,
                "Check 2 (3D Shoot-on-the-Move, %d valid + %d OOB): max |err_s| = %.4f in (<0.5), max |err_y| = %.4f in (<0.2)%n",
                validCount, invalidCount, maxErrS, maxErrY);
    }

    private static Params parseArgs(String[] args) {
        Params p = new Params();
        for (int i = 0; i < args.length; i++) {
            String k = args[i];
            if (i + 1 >= args.length) {
                throw new IllegalArgumentException("Missing value for argument: " + k);
            }
            String v = args[++i];
            switch (k) {
                case "--kvMax": p.kvMax = Double.parseDouble(v); break;
                case "--dkv": p.dkv = Double.parseDouble(v); break;
                case "--hTau": p.hTau = Double.parseDouble(v); break;
                case "--theta0": p.theta0Deg = Double.parseDouble(v); break;
                case "--thetaSlope": p.thetaSlopeDeg = Double.parseDouble(v); break;
                case "--cd": p.cd = Double.parseDouble(v); break;
                case "--z0": p.launchZIn = Double.parseDouble(v); break;
                case "--margin": p.marginIn = Double.parseDouble(v); break;
                case "--out": p.outPath = v; break;
                default: throw new IllegalArgumentException("Unknown argument: " + k);
            }
        }
        p.initDerived();
        return p;
    }

    public static void main(String[] args) throws Exception {
        Params p = parseArgs(args);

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
                "Generated %s (%d bytes) in %.3f s: grid %dx%dx%d = %d cells, valid = %d (%.1f%%)%n",
                outFile.getAbsolutePath(), outFile.length(), genSec,
                loaded.nd, loaded.nv, loaded.nh, totalCells, validCells, 100.0 * validCells / totalCells);
        System.out.printf(Locale.US,
                "hoodOpt range: d=%.0f -> %.3f, d=%.0f -> %.3f (monotonic non-decreasing verified)%n",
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
        System.out.println("ALL VALIDATION CHECKS PASSED.");
    }
}
