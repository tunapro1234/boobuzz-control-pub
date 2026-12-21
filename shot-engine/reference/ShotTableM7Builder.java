/*
 * REFERENCE CODE ONLY — Team #25577 TeamCode integration, requires FTC SDK / Pedro Pathing / RobotConstants.
 * For standalone pure-Java 8 runtime & generator, use shot-engine/java/{ShotTableM7,ShotTableGen,BucketShotSolver}.java.
 */
package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Hood;

import java.util.Arrays;

/**
 * Fast on-hub M7 3D shot lookup table builder (zero external dependencies).
 *
 * <p>Implements the exact M7 2D RK4 + cubic Hermite inclined-mouth crossing physics from
 * {@code ShotTableGen.java} using live tunables from {@link ShotTable}, {@link FieldGeom},
 * and {@link Hood}. Optimized for Control Hub (Snapdragon 410 Cortex-A53):
 * <ul>
 *   <li>Compact grid: ND=46 (20..110 in, step 2.0 in), NV=20 (-110..+80 in/s, step 10 in/s), NH=18.</li>
 *   <li>Coarse RPM sweep hoisted across all ND distances per (v_rad, hood) pair.</li>
 *   <li>Bracketed secant/bisection refinement (~5 RK4 evals per root) + dt = 0.035 s Hermite crossing.</li>
 *   <li>Stationary hoodOpt derived from the 3D table's v_rad=0 slice + smoothing + PAVA.</li>
 * </ul>
 */
public final class ShotTableM7Builder {
    private ShotTableM7Builder() { }

    public static final double IN_TO_M = 0.0254;
    public static final double M_TO_IN = 1.0 / IN_TO_M;
    public static final double G_MPS2 = 9.81;

    // Grid specification
    public static final double D_MIN = 20.0;
    public static final double D_STEP = 2.0;
    public static final int ND = 46; // 20.0 .. 110.0 in

    public static final double V_MIN = -110.0;
    public static final double V_STEP = 10.0;
    public static final int NV = 20; // -110.0 .. +80.0 in/s

    public static final int NH = 18;

    // Default M7 aerodynamic constants
    public static final double DEFAULT_KV_MAX = 0.1572;
    public static final double DEFAULT_DKV = 0.0;
    public static final double DEFAULT_H_TAU = 0.01634;
    public static final double DEFAULT_THETA0_DEG = 82.80;
    public static final double DEFAULT_THETA_SLOPE_DEG = -33.65;
    public static final double DEFAULT_CD = 0.020;
    public static final double DEFAULT_LAUNCH_Z_IN = 10.0;
    public static final double DEFAULT_MARGIN_IN = 2.0;

    // Physical & validity constants (matching ShotTableGen)
    public static final double MIN_RPM = 600.0;
    public static final double MAX_RPM = 3000.0;
    public static final double MIN_ENTRY_DEG = -55.0;
    public static final double MAX_ENTRY_DEG = 10.0;

    // RK4 & root-finder settings
    public static final double RK4_DT = 0.040;
    private static final double MAX_FLIGHT_TIME_S = 5.0;
    private static final double COARSE_RPM_STEP = 60.0;
    private static final int ROOT_MAX_ITERS = 12;
    private static final double ROOT_RPM_TOL = 0.35;
    private static final double ROOT_S_TOL_IN = 0.02;

    // hoodOpt penalty constants (matching ShotTableGen & ShotPhysics)
    private static final double TARGET_ENTRY_DEG = -10.0;
    private static final double PREFERRED_MAX_RPM = 1950.0;

    /** Immutable snapshot of live physics & target-mouth parameters for background table build. */
    public static final class Params {
        public final double kvMax;
        public final double dkv;
        public final double hTau;
        public final double theta0Deg;
        public final double thetaSlopeDeg;
        public final double cd;
        public final double launchZIn;
        public final double marginIn;
        public final double hMin;
        public final double hMax;
        public final double mouthBottomZIn;
        public final double mouthApexIn;
        public final double hiveTiltDeg;

        final double sinTilt;
        final double cosTilt;
        final double tanTilt;
        final double zTargetIn;
        final double halfSpanIn;

        public Params(double kvMax, double dkv, double hTau, double theta0Deg, double thetaSlopeDeg,
                      double cd, double launchZIn, double marginIn, double hMin, double hMax,
                      double mouthBottomZIn, double mouthApexIn, double hiveTiltDeg) {
            this.kvMax = sanitize(kvMax, DEFAULT_KV_MAX, 0.01, 2.0);
            this.dkv = Double.isFinite(dkv) ? dkv : DEFAULT_DKV;
            this.hTau = sanitize(hTau, DEFAULT_H_TAU, 1e-4, 10.0);
            this.theta0Deg = sanitize(theta0Deg, DEFAULT_THETA0_DEG, 10.0, 89.5);
            this.thetaSlopeDeg = sanitize(thetaSlopeDeg, DEFAULT_THETA_SLOPE_DEG, -85.0, 85.0);
            this.cd = sanitize(cd, DEFAULT_CD, 0.0, 0.25);
            this.launchZIn = sanitize(launchZIn, DEFAULT_LAUNCH_Z_IN, 0.0, 60.0);
            this.marginIn = sanitize(marginIn, DEFAULT_MARGIN_IN, 0.0, 20.0);

            double loH = Double.isFinite(hMin) ? hMin : RobotConstants.HOOD_MIN;
            double hiH = Double.isFinite(hMax) ? hMax : RobotConstants.HOOD_MAX;
            if (loH > hiH) {
                double tmp = loH;
                loH = hiH;
                hiH = tmp;
            }
            if (hiH - loH < 0.02) {
                loH = Math.min(RobotConstants.HOOD_MIN, RobotConstants.HOOD_MAX);
                hiH = Math.max(RobotConstants.HOOD_MIN, RobotConstants.HOOD_MAX);
            }
            this.hMin = loH;
            this.hMax = hiH;

            this.mouthBottomZIn = sanitize(mouthBottomZIn, 53.5, 10.0, 120.0);
            this.mouthApexIn = sanitize(mouthApexIn, 14.0, 2.0, 48.0);
            this.hiveTiltDeg = sanitize(hiveTiltDeg, 30.0, 5.0, 85.0);

            double tiltRad = Math.toRadians(this.hiveTiltDeg);
            this.sinTilt = Math.sin(tiltRad);
            this.cosTilt = Math.cos(tiltRad);
            this.tanTilt = this.sinTilt / this.cosTilt;
            this.zTargetIn = this.mouthBottomZIn + 0.5 * this.mouthApexIn * this.cosTilt;
            this.halfSpanIn = Math.max(0.5, 0.5 * this.mouthApexIn - this.marginIn);
        }

        /** Captures current live tunables from ShotTable, FieldGeom, and Hood on the calling thread. */
        public static Params captureLive() {
            double rawMin = Double.isFinite(Hood.hoodMin) ? Hood.hoodMin : RobotConstants.HOOD_MIN;
            double rawMax = Double.isFinite(Hood.hoodMax) ? Hood.hoodMax : RobotConstants.HOOD_MAX;
            double loH = Math.min(rawMin, rawMax);
            double hiH = Math.max(rawMin, rawMax);
            if (hiH - loH < 0.02) {
                loH = Math.min(RobotConstants.HOOD_MIN, RobotConstants.HOOD_MAX);
                hiH = Math.max(RobotConstants.HOOD_MIN, RobotConstants.HOOD_MAX);
            }
            return new Params(
                    ShotTable.physKv,
                    ShotTable.physKvHoodSlope,
                    DEFAULT_H_TAU,
                    ShotTable.physTheta0Deg,
                    ShotTable.physThetaSlopeDeg,
                    DEFAULT_CD,
                    ShotTable.physLaunchZIn,
                    ShotTable.physMarginIn,
                    loH,
                    hiH,
                    FieldGeom.mouthBottomZIn,
                    FieldGeom.mouthApexIn,
                    FieldGeom.hiveTiltDeg
            );
        }

        double kv(double hood) {
            return kvMax - dkv * Math.exp(-hood / hTau);
        }

        double thetaDeg(double hood) {
            return theta0Deg + thetaSlopeDeg * hood;
        }
    }

    private static double sanitize(double v, double fallback, double lo, double hi) {
        if (!Double.isFinite(v)) return fallback;
        return Math.max(lo, Math.min(hi, v));
    }

    // Cubic Hermite evaluation on tau in [0, 1]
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

    /**
     * Single 2D RK4 flight simulation until inclined mouth plane crossing at distance dM.
     * On crossing: writes {sMouthIn, tofS, entryDeg} into out3 and returns true.
     */
    private static boolean simulate2D(double dM, double vRadMps, double kv, double cosTh, double sinTh,
                                      double rpm, double cd, double launchZM, double zTargetM,
                                      double sinTilt, double cosTilt, double[] out3) {
        double v0 = kv * rpm * IN_TO_M;
        double vx = v0 * cosTh + vRadMps;
        double vz = v0 * sinTh;
        double x = 0.0;
        double z = launchZM;
        double dt = RK4_DT;
        double halfDt = 0.5 * dt;
        double dt6 = dt / 6.0;
        double t = 0.0;

        int maxSteps = (int) Math.ceil(MAX_FLIGHT_TIME_S / dt);
        for (int step = 0; step < maxSteps; step++) {
            double sp0 = Math.sqrt(vx * vx + vz * vz);
            double ax0 = -cd * sp0 * vx;
            double az0 = -G_MPS2 - cd * sp0 * vz;

            double vx1 = vx + halfDt * ax0;
            double vz1 = vz + halfDt * az0;
            double sp1 = Math.sqrt(vx1 * vx1 + vz1 * vz1);
            double ax1 = -cd * sp1 * vx1;
            double az1 = -G_MPS2 - cd * sp1 * vz1;

            double vx2 = vx + halfDt * ax1;
            double vz2 = vz + halfDt * az1;
            double sp2 = Math.sqrt(vx2 * vx2 + vz2 * vz2);
            double ax2 = -cd * sp2 * vx2;
            double az2 = -G_MPS2 - cd * sp2 * vz2;

            double vx3 = vx + dt * ax2;
            double vz3 = vz + dt * az2;
            double sp3 = Math.sqrt(vx3 * vx3 + vz3 * vz3);
            double ax3 = -cd * sp3 * vx3;
            double az3 = -G_MPS2 - cd * sp3 * vz3;

            double nx = x + dt6 * (vx + 2.0 * vx1 + 2.0 * vx2 + vx3);
            double nz = z + dt6 * (vz + 2.0 * vz1 + 2.0 * vz2 + vz3);
            double nvx = vx + dt6 * (ax0 + 2.0 * ax1 + 2.0 * ax2 + ax3);
            double nvz = vz + dt6 * (az0 + 2.0 * az1 + 2.0 * az2 + az3);

            double f0 = (x - dM) * (-cosTilt) + (z - zTargetM) * sinTilt;
            double f1 = (nx - dM) * (-cosTilt) + (nz - zTargetM) * sinTilt;

            if (f0 > 0.0 && f1 <= 0.0) {
                double nsp = Math.sqrt(nvx * nvx + nvz * nvz);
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
                    out3[0] = ((xc - dM) * sinTilt + (zc - zTargetM) * cosTilt) * M_TO_IN;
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

            if (z < 0.0 && vz < 0.0) break;
            if (f1 < 0.0 && (-nvx * cosTilt + nvz * sinTilt) < 0.0) break;
        }
        return false;
    }

    /**
     * Hoisted coarse sweep: integrates ONE trajectory for (vRad, hood, rpm) and records the first
     * front-face mouth crossing sMouthIn for every grid distance d_i crossed along the flight.
     */
    private static void sweepTrajectoryAcrossD(double vRadMps, double kv, double cosTh, double sinTh,
                                               double rpm, double cd, double launchZM, double zTargetM,
                                               double sinTilt, double cosTilt, double tanTilt,
                                               double[] dMeters, double dMaxM,
                                               boolean[] swCrossed, double[] swS, int base) {
        double v0 = kv * rpm * IN_TO_M;
        double vx = v0 * cosTh + vRadMps;
        double vz = v0 * sinTh;
        double x = 0.0;
        double z = launchZM;
        double dt = RK4_DT;
        double halfDt = 0.5 * dt;
        double dt6 = dt / 6.0;

        int maxSteps = (int) Math.ceil(MAX_FLIGHT_TIME_S / dt);
        double dMinIn = D_MIN;
        double dMaxIn = D_MIN + (ND - 1) * D_STEP;
        double invDStep = 1.0 / D_STEP;

        for (int step = 0; step < maxSteps; step++) {
            double sp0 = Math.sqrt(vx * vx + vz * vz);
            double ax0 = -cd * sp0 * vx;
            double az0 = -G_MPS2 - cd * sp0 * vz;

            double vx1 = vx + halfDt * ax0;
            double vz1 = vz + halfDt * az0;
            double sp1 = Math.sqrt(vx1 * vx1 + vz1 * vz1);
            double ax1 = -cd * sp1 * vx1;
            double az1 = -G_MPS2 - cd * sp1 * vz1;

            double vx2 = vx + halfDt * ax1;
            double vz2 = vz + halfDt * az1;
            double sp2 = Math.sqrt(vx2 * vx2 + vz2 * vz2);
            double ax2 = -cd * sp2 * vx2;
            double az2 = -G_MPS2 - cd * sp2 * vz2;

            double vx3 = vx + dt * ax2;
            double vz3 = vz + dt * az2;
            double sp3 = Math.sqrt(vx3 * vx3 + vz3 * vz3);
            double ax3 = -cd * sp3 * vx3;
            double az3 = -G_MPS2 - cd * sp3 * vz3;

            double nx = x + dt6 * (vx + 2.0 * vx1 + 2.0 * vx2 + vx3);
            double nz = z + dt6 * (vz + 2.0 * vz1 + 2.0 * vz2 + vz3);
            double nvx = vx + dt6 * (ax0 + 2.0 * ax1 + 2.0 * ax2 + ax3);
            double nvz = vz + dt6 * (az0 + 2.0 * az1 + 2.0 * az2 + az3);

            // f(dM) = (dM - u) * cosTilt where u = x - (z - zTargetM) * tanTilt.
            // Since cosTilt > 0: f0 > 0 && f1 <= 0  <=>  u0 < dM <= u1.
            double u0 = x - (z - zTargetM) * tanTilt;
            double u1 = nx - (nz - zTargetM) * tanTilt;

            if (u1 > u0) {
                double u0In = u0 * M_TO_IN;
                double u1In = u1 * M_TO_IN;
                if (u1In >= dMinIn && u0In < dMaxIn) {
                    int iStart = Math.max(0, (int) Math.floor((u0In - dMinIn) * invDStep));
                    int iEnd = Math.min(ND - 1, (int) Math.ceil((u1In - dMinIn) * invDStep));
                    boolean haveEndAccel = false;
                    double nax = 0.0, naz = 0.0, df0 = 0.0, df1 = 0.0;
                    for (int i = iStart; i <= iEnd; i++) {
                        int idx = base + i;
                        if (swCrossed[idx]) continue;
                        double dM = dMeters[i];
                        double f0 = (x - dM) * (-cosTilt) + (z - zTargetM) * sinTilt;
                        double f1 = (nx - dM) * (-cosTilt) + (nz - zTargetM) * sinTilt;
                        if (f0 > 0.0 && f1 <= 0.0) {
                            if (!haveEndAccel) {
                                double nsp = Math.sqrt(nvx * nvx + nvz * nvz);
                                nax = -cd * nsp * nvx;
                                naz = -G_MPS2 - cd * nsp * nvz;
                                df0 = (-vx * cosTilt + vz * sinTilt) * dt;
                                df1 = (-nvx * cosTilt + nvz * sinTilt) * dt;
                                haveEndAccel = true;
                            }
                            double tau = solveHermiteRoot(f0, df0, f1, df1);
                            double xc = hermiteVal(x, vx * dt, nx, nvx * dt, tau);
                            double vxc = hermiteVal(vx, ax0 * dt, nvx, nax * dt, tau);
                            double vzc = hermiteVal(vz, az0 * dt, nvz, naz * dt, tau);
                            if (xc > 0.0 && (-vxc * cosTilt + vzc * sinTilt) < 0.0) {
                                double zc = hermiteVal(z, vz * dt, nz, nvz * dt, tau);
                                swCrossed[idx] = true;
                                swS[idx] = ((xc - dM) * sinTilt + (zc - zTargetM) * cosTilt) * M_TO_IN;
                            }
                        }
                    }
                }
            }

            x = nx;
            z = nz;
            vx = nvx;
            vz = nvz;

            if (z < 0.0 && vz < 0.0) break;
            if (u1 > dMaxM && (-nvx * cosTilt + nvz * sinTilt) < 0.0) break;
        }
    }

    /**
     * Refines RPM root for sMouthIn == targetS within [rLo, rHi] using safeguarded secant/bisection.
     * Writes entryDeg at the solved RPM into entryOut[0] (or NaN if crossing failed).
     */
    private static double solveRpmForS(double dM, double vRadMps, double kv, double cosTh, double sinTh,
                                       double targetS, double rLo, boolean loCrossed, double sLo,
                                       double rHi, double sHi,
                                       double cd, double launchZM, double zTargetM,
                                       double sinTilt, double cosTilt,
                                       double[] simBuf, double[] entryOut) {
        double lo = rLo;
        double hi = rHi;
        boolean loValOk = loCrossed;
        double fLo = loValOk ? (sLo - targetS) : Double.NaN;
        double fHi = sHi - targetS;

        for (int it = 0; it < ROOT_MAX_ITERS; it++) {
            double span = hi - lo;
            if (span < ROOT_RPM_TOL) break;
            double mid;
            if (loValOk && it < 6 && Math.abs(fHi - fLo) > 1e-9) {
                double sec = lo - fLo * span / (fHi - fLo);
                double pad = 0.1 * span;
                mid = (sec > lo + pad && sec < hi - pad) ? sec : (lo + 0.5 * span);
            } else {
                mid = lo + 0.5 * span;
            }
            boolean crossed = simulate2D(dM, vRadMps, kv, cosTh, sinTh, mid,
                    cd, launchZM, zTargetM, sinTilt, cosTilt, simBuf);
            if (crossed && Math.abs(simBuf[0] - targetS) < ROOT_S_TOL_IN) {
                entryOut[0] = simBuf[2];
                return mid;
            }
            if (crossed && simBuf[0] >= targetS) {
                hi = mid;
                fHi = simBuf[0] - targetS;
            } else {
                lo = mid;
                loValOk = crossed;
                fLo = crossed ? (simBuf[0] - targetS) : Double.NaN;
            }
        }
        double res = 0.5 * (lo + hi);
        if (simulate2D(dM, vRadMps, kv, cosTh, sinTh, res,
                cd, launchZM, zTargetM, sinTilt, cosTilt, simBuf)) {
            entryOut[0] = simBuf[2];
            return res;
        }
        entryOut[0] = Double.NaN;
        return Double.NaN;
    }

    private static double scoreStationary(double rpmMin, double rpmMax, double entryDeg) {
        double rpmMid = 0.5 * (rpmMin + rpmMax);
        double tol = 0.5 * (rpmMax - rpmMin);
        double dEnt = entryDeg - TARGET_ENTRY_DEG;
        double entryPen = 0.008 * dEnt * dEnt;
        double ascPen = entryDeg > 0.0 ? (0.06 * entryDeg * entryDeg) : 0.0;
        double rpmPen = 0.03 * Math.max(0.0, rpmMid - 1100.0);
        if (rpmMid > PREFERRED_MAX_RPM) {
            rpmPen += 200.0 + 0.5 * (rpmMid - PREFERRED_MAX_RPM);
        }
        return tol - entryPen - ascPen - rpmPen;
    }

    private static void computeHoodOpt(ShotTableM7.TableData tbl, float[] outHoodOpt) {
        double hMin = tbl.hMin;
        double hStep = tbl.hStep;
        double hMax = tbl.hMax;
        int jZero = Math.max(0, Math.min(NV - 1, (int) Math.round((0.0 - V_MIN) / V_STEP)));
        double[] raw = new double[ND];
        boolean[] hasValid = new boolean[ND];
        double[] scores = new double[NH];
        boolean[] kValid = new boolean[NH];
        double[] probe = new double[4];

        for (int i = 0; i < ND; i++) {
            double d = D_MIN + i * D_STEP;
            double bestScore = -1e18;
            int bestK = -1;
            for (int k = 0; k < NH; k++) {
                int cellIdx = tbl.idx(i, jZero, k);
                float rMin = tbl.rpmMin[cellIdx];
                float rMax = tbl.rpmMax[cellIdx];
                float ent = tbl.entryDeg[cellIdx];
                if (Float.isFinite(rMin) && Float.isFinite(rMax) && Float.isFinite(ent)) {
                    double sc = scoreStationary(rMin, rMax, ent);
                    scores[k] = sc;
                    kValid[k] = true;
                    if (bestK < 0 || sc > bestScore) {
                        bestScore = sc;
                        bestK = k;
                    }
                } else {
                    kValid[k] = false;
                }
            }
            if (bestK >= 0) {
                double bestH = hMin + bestK * hStep;
                // Sub-grid parabolic peak refinement across (bestK-1, bestK, bestK+1) avoids snapping to grid vertices
                if (bestK > 0 && bestK < NH - 1 && kValid[bestK - 1] && kValid[bestK + 1]) {
                    double sL = scores[bestK - 1];
                    double sC = scores[bestK];
                    double sR = scores[bestK + 1];
                    double denom = sL - 2.0 * sC + sR;
                    if (denom < -1e-9) {
                        double delta = 0.5 * (sL - sR) / denom;
                        delta = Math.max(-0.5, Math.min(0.5, delta));
                        double candH = Math.max(hMin, Math.min(hMax, bestH + delta * hStep));
                        if (tbl.trilinear(d, 0.0, candH, probe)) {
                            bestH = candH;
                        }
                    }
                }
                raw[i] = bestH;
                hasValid[i] = true;
            } else {
                raw[i] = hMin;
                hasValid[i] = false;
            }
        }

        // Fill invalid edge distances by nearest valid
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

        // Weighted moving average over +-3 in (at D_STEP=2 in: [0.5, 1, 1, 1, 0.5] / 4) matching ShotTableGen's +-3 in smoothing
        double[] smoothed = new double[ND];
        final double[] weights = {0.5, 1.0, 1.0, 1.0, 0.5};
        for (int i = 0; i < ND; i++) {
            double sum = 0.0;
            double wSum = 0.0;
            for (int r = -2; r <= 2; r++) {
                int ii = Math.min(ND - 1, Math.max(0, i + r));
                double w = weights[r + 2];
                sum += w * raw[ii];
                wSum += w;
            }
            smoothed[i] = sum / wSum;
        }

        // Pool Adjacent Violators Algorithm (PAVA, non-decreasing)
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
            double val = Math.max(hMin, Math.min(hMax, pavaVal[b]));
            for (int c = 0; c < pavaLen[b]; c++) {
                double d = D_MIN + idx * D_STEP;
                double chosen = val;
                if (hasValid[idx] && !tbl.trilinear(d, 0.0, chosen, probe)) {
                    chosen = raw[idx];
                }
                if (idx > 0 && chosen < outHoodOpt[idx - 1]) chosen = outHoodOpt[idx - 1];
                outHoodOpt[idx] = (float) chosen;
                idx++;
            }
        }
    }

    /** Builds a fresh M7 3D TableData from the given immutable Params snapshot. */
    public static ShotTableM7.TableData build(Params p) {
        if (p == null) {
            throw new IllegalArgumentException("Params must not be null");
        }
        double hMin = p.hMin;
        double hStep = (p.hMax - p.hMin) / (NH - 1);

        int total = ND * NV * NH;
        float[] rpmMin = new float[total];
        float[] rpmMax = new float[total];
        float[] tof = new float[total];
        float[] entryDeg = new float[total];
        Arrays.fill(rpmMin, Float.NaN);
        Arrays.fill(rpmMax, Float.NaN);
        Arrays.fill(tof, Float.NaN);
        Arrays.fill(entryDeg, Float.NaN);

        double[] dMeters = new double[ND];
        for (int i = 0; i < ND; i++) {
            dMeters[i] = (D_MIN + i * D_STEP) * IN_TO_M;
        }
        double dMaxM = dMeters[ND - 1];
        double launchZM = p.launchZIn * IN_TO_M;
        double zTargetM = p.zTargetIn * IN_TO_M;
        double loTarget = -p.halfSpanIn;
        double hiTarget = +p.halfSpanIn;

        int nSweep = (int) Math.round((MAX_RPM - MIN_RPM) / COARSE_RPM_STEP) + 1;
        double[] swRpm = new double[nSweep];
        for (int s = 0; s < nSweep; s++) {
            swRpm[s] = (s == nSweep - 1) ? MAX_RPM : (MIN_RPM + s * COARSE_RPM_STEP);
        }
        boolean[] swCrossed = new boolean[nSweep * ND];
        double[] swS = new double[nSweep * ND];
        double[] simBuf = new double[3];
        double[] eOut = new double[1];

        int validCount = 0;

        for (int k = 0; k < NH; k++) {
            double h = hMin + k * hStep;
            double kv = p.kv(h);
            double th = Math.toRadians(p.thetaDeg(h));
            double cosTh = Math.cos(th);
            double sinTh = Math.sin(th);
            if (!Double.isFinite(kv) || kv <= 1e-6 || cosTh <= 1e-6) continue;

            for (int j = 0; j < NV; j++) {
                double vRadMps = (V_MIN + j * V_STEP) * IN_TO_M;
                Arrays.fill(swCrossed, false);

                for (int s = 0; s < nSweep; s++) {
                    sweepTrajectoryAcrossD(vRadMps, kv, cosTh, sinTh, swRpm[s],
                            p.cd, launchZM, zTargetM, p.sinTilt, p.cosTilt, p.tanTilt,
                            dMeters, dMaxM, swCrossed, swS, s * ND);
                }

                for (int i = 0; i < ND; i++) {
                    // At MIN_RPM, must not already be above loTarget (matching ShotTableGen)
                    if (swCrossed[i] && swS[i] > loTarget) continue;

                    int sLo = -1;
                    int sHi = -1;
                    boolean prevAboveLo = swCrossed[i] && swS[i] >= loTarget;
                    boolean prevAboveHi = swCrossed[i] && swS[i] >= hiTarget;

                    for (int s = 1; s < nSweep; s++) {
                        int idx = s * ND + i;
                        boolean c = swCrossed[idx];
                        boolean curAboveLo = c && swS[idx] >= loTarget;
                        if (sLo < 0 && !prevAboveLo && curAboveLo) {
                            sLo = s - 1;
                        }
                        boolean curAboveHi = c && swS[idx] >= hiTarget;
                        if (sHi < 0 && !prevAboveHi && curAboveHi) {
                            sHi = s - 1;
                            break;
                        }
                        prevAboveLo = curAboveLo;
                        prevAboveHi = curAboveHi;
                    }
                    if (sLo < 0 || sHi < 0) continue;

                    double dM = dMeters[i];
                    int loBase0 = sLo * ND + i;
                    int loBase1 = (sLo + 1) * ND + i;
                    double rMin = solveRpmForS(dM, vRadMps, kv, cosTh, sinTh, loTarget,
                            swRpm[sLo], swCrossed[loBase0], swS[loBase0],
                            swRpm[sLo + 1], swS[loBase1],
                            p.cd, launchZM, zTargetM, p.sinTilt, p.cosTilt, simBuf, eOut);
                    double eMin = eOut[0];
                    if (!Double.isFinite(rMin) || !Double.isFinite(eMin)
                            || eMin < MIN_ENTRY_DEG || eMin > MAX_ENTRY_DEG) {
                        continue;
                    }

                    int hiBase0 = sHi * ND + i;
                    int hiBase1 = (sHi + 1) * ND + i;
                    double rMax = solveRpmForS(dM, vRadMps, kv, cosTh, sinTh, hiTarget,
                            swRpm[sHi], swCrossed[hiBase0], swS[hiBase0],
                            swRpm[sHi + 1], swS[hiBase1],
                            p.cd, launchZM, zTargetM, p.sinTilt, p.cosTilt, simBuf, eOut);
                    double eMax = eOut[0];
                    if (!Double.isFinite(rMax) || !Double.isFinite(eMax)
                            || eMax < MIN_ENTRY_DEG || eMax > MAX_ENTRY_DEG) {
                        continue;
                    }

                    if (!(rMin >= MIN_RPM && rMax <= MAX_RPM && rMin < rMax)) continue;

                    double rMid = 0.5 * (rMin + rMax);
                    if (!simulate2D(dM, vRadMps, kv, cosTh, sinTh, rMid,
                            p.cd, launchZM, zTargetM, p.sinTilt, p.cosTilt, simBuf)) {
                        continue;
                    }
                    double eMid = simBuf[2];
                    if (eMid < MIN_ENTRY_DEG || eMid > MAX_ENTRY_DEG) continue;

                    int cellIdx = (i * NV + j) * NH + k;
                    rpmMin[cellIdx] = (float) rMin;
                    rpmMax[cellIdx] = (float) rMax;
                    tof[cellIdx] = (float) simBuf[1];
                    entryDeg[cellIdx] = (float) eMid;
                    validCount++;
                }
            }
        }

        if (validCount == 0) {
            throw new IllegalStateException("no valid M7 cells for current parameters");
        }

        float[] hoodOpt = new float[ND];
        ShotTableM7.TableData tbl = new ShotTableM7.TableData(
                p.kvMax, p.dkv, p.hTau, p.theta0Deg, p.thetaSlopeDeg, p.cd, p.launchZIn, p.marginIn,
                D_MIN, D_STEP, ND, V_MIN, V_STEP, NV, hMin, hStep, NH,
                hoodOpt, rpmMin, rpmMax, tof, entryDeg);
        computeHoodOpt(tbl, hoodOpt);
        return tbl;
    }
}
