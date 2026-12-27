package org.firstinspires.ftc.teamcode;

import java.util.Arrays;

/**
 * Pure Java 8 parametric velocity feedforward model for FTC turret actuators
 * (continuous DC motors, saturating CR servos, and deadband-jump CR servos).
 *
 * <p>Supports asymmetric positive (+) and negative (-) directions, shooter-RPM
 * gyroscopic friction coupling ({@code kSGyroPerKrpm}, {@code kVGyroPerKrpm}),
 * explicit static-breakout and minimum-sustainable-speed tracking
 * ({@code uBreakout}, {@code omegaMinMoveDegS}), and BIC parametric model
 * competition across {@link ModelType#LINEAR} and {@link ModelType#RATIONAL}.
 *
 * <p>Zero heap allocations on hot-path evaluation methods
 * ({@link #powerForSpeed}, {@link #steadySpeedForPower}, {@link #localKv}).
 */
public final class TurretFfModel {

    public enum ModelType {
        /** u(w) = kS + kV * w */
        LINEAR,
        /** u(w) = kS + a * w / (omegaAsym - w), saturating CR servo curve */
        RATIONAL
    }

    /** Threshold above which a sweep sample counts as sustained physical motion (deg/s). */
    public static final double MOVE_DETECT_DEG_S = 3.0;
    /** Threshold above which an actuator is treated as having a hard deadband jump (deg/s). */
    public static final double DEADBAND_JUMP_THRESH_DEG_S = 10.0;
    /** Gall's Law tolerance: prefer LINEAR if its RMSE is within 1.5% (or noise floor) of best complex model. */
    private static final double LINEAR_GALL_PREF_FACTOR = 1.015;
    /** Noise-floor RMSE margin (in 12V power units) below which extra model complexity is noise overfitting. */
    private static final double LINEAR_NOISE_FLOOR_U = 0.003;

    /** Single-direction parametric feedforward model (all quantities stored as non-negative magnitudes). */
    public static final class DirModel {
        public ModelType modelType = ModelType.LINEAR;
        public double kS = 0.05;
        public double kV = 0.0025;
        public double a = 0.05;
        public double omegaAsym = 260.0;

        /** Measured minimum 12V-equivalent power where turret breaks static friction and moves. */
        public double uBreakout = 0.05;
        /** Measured minimum sustainable angular speed at breakout (deg/s). */
        public double omegaMinMoveDegS = 0.0;
        /** Measured maximum speed at u = 1.0 (deg/s). */
        public double omegaMaxDegS = 360.0;

        // Fit diagnostics
        public double rmseU = 0.0;
        public double r2 = 1.0;
        public double bic = 0.0;
        public int fitSampleCount = 0;

        public DirModel copy() {
            DirModel c = new DirModel();
            c.modelType = this.modelType;
            c.kS = this.kS;
            c.kV = this.kV;
            c.a = this.a;
            c.omegaAsym = this.omegaAsym;
            c.uBreakout = this.uBreakout;
            c.omegaMinMoveDegS = this.omegaMinMoveDegS;
            c.omegaMaxDegS = this.omegaMaxDegS;
            c.rmseU = this.rmseU;
            c.r2 = this.r2;
            c.bic = this.bic;
            c.fitSampleCount = this.fitSampleCount;
            return c;
        }

        /** Raw continuous parametric curve u(w) for w >= 0 with additive gyro friction (dkS, dkV). */
        double evalCurve(double w, double dkS, double dkV) {
            double kSEff = Math.max(0.0, kS + dkS);
            double wClamped = Math.max(0.0, w);
            if (modelType == ModelType.RATIONAL) {
                double asym = Math.max(20.0, omegaAsym);
                double wLim = Math.min(wClamped, 0.985 * asym);
                double aSafe = Math.max(1e-9, a);
                return kSEff + (aSafe * wLim) / (asym - wLim) + dkV * wLim;
            }
            double kvEff = Math.max(1e-6, kV + dkV);
            return kSEff + kvEff * wClamped;
        }

        /**
         * Magnitude of 12V-equivalent power required for target speed magnitude {@code w >= 0}.
         * Never hallucinates sub-breakout creep for deadband-jump actuators.
         */
        public double powerForSpeedMag(double w, double dkS, double dkV) {
            if (!Double.isFinite(w) || w <= 1e-6) {
                return 0.0;
            }
            double uBreakEff = effectiveBreakout(dkS);
            if (omegaMinMoveDegS > DEADBAND_JUMP_THRESH_DEG_S) {
                double wEval = Math.max(w, omegaMinMoveDegS);
                return Math.max(uBreakEff, evalCurve(wEval, dkS, dkV));
            }
            return Math.max(0.0, evalCurve(w, dkS, dkV));
        }

        /**
         * Exact steady-state speed magnitude (deg/s) for 12V-equivalent power magnitude {@code u >= 0}.
         * Returns strictly 0 below effective static breakout power so deadband-jump actuators never
         * hallucinate smooth low-speed creep.
         */
        public double steadySpeedForPowerMag(double u, double dkS, double dkV) {
            if (!Double.isFinite(u) || u <= 1e-9) {
                return 0.0;
            }
            double uBreakEff = effectiveBreakout(dkS);
            if (u < uBreakEff - 1e-9) {
                return 0.0;
            }
            double kSEff = Math.max(0.0, kS + dkS);
            double du = u - kSEff;
            if (du <= 0.0) {
                return omegaMinMoveDegS > DEADBAND_JUMP_THRESH_DEG_S ? omegaMinMoveDegS : 0.0;
            }

            double wEq;
            if (modelType == ModelType.RATIONAL) {
                double asym = Math.max(20.0, omegaAsym);
                double aSafe = Math.max(1e-9, a);
                if (dkV <= 1e-9) {
                    wEq = (asym * du) / (aSafe + du);
                } else {
                    // Exact closed-form root of: dkV * w^2 - (a + du + dkV*asym) * w + du*asym = 0
                    double B = aSafe + du + dkV * asym;
                    double disc = Math.max(0.0, B * B - 4.0 * dkV * du * asym);
                    wEq = (B - Math.sqrt(disc)) / (2.0 * dkV);
                }
                wEq = Math.min(wEq, 0.99 * asym);
            } else {
                double kvEff = Math.max(1e-6, kV + dkV);
                wEq = du / kvEff;
            }

            if (omegaMinMoveDegS > DEADBAND_JUMP_THRESH_DEG_S) {
                wEq = Math.max(omegaMinMoveDegS, wEq);
            }
            return Math.max(0.0, wEq);
        }

        /** Clamped finite local slope du/dw [u12V / (deg/s)] at speed magnitude {@code w >= 0}. */
        public double localKvMag(double w, double dkV) {
            double wRef = Math.max(Math.max(1.0, omegaMinMoveDegS), Math.abs(w));
            double slope;
            if (modelType == ModelType.RATIONAL) {
                double asym = Math.max(20.0, omegaAsym);
                double wLim = Math.min(wRef, 0.95 * asym);
                double denom = asym - wLim;
                double aSafe = Math.max(1e-9, a);
                slope = (aSafe * asym) / (denom * denom) + dkV;
            } else {
                slope = Math.max(1e-6, kV) + dkV;
            }
            return clamp(slope, 1e-5, 0.25);
        }

        public double effectiveBreakout(double dkS) {
            if (omegaMinMoveDegS > DEADBAND_JUMP_THRESH_DEG_S) {
                return Math.max(0.0, uBreakout + dkS);
            }
            return Math.max(0.0, Math.min(uBreakout, kS) + dkS);
        }
    }

    public final DirModel pos = new DirModel();
    public final DirModel neg = new DirModel();

    /** Additive static power increase per 1000 shooter RPM (gyroscopic bearing friction). */
    public double kSGyroPerKrpm = 0.0;
    /** Additive viscous power slope increase per 1000 shooter RPM [u12V / ((deg/s) * kRPM)]. */
    public double kVGyroPerKrpm = 0.0;

    public TurretFfModel() { }

    public TurretFfModel copy() {
        TurretFfModel c = new TurretFfModel();
        copyDir(this.pos, c.pos);
        copyDir(this.neg, c.neg);
        c.kSGyroPerKrpm = this.kSGyroPerKrpm;
        c.kVGyroPerKrpm = this.kVGyroPerKrpm;
        return c;
    }

    public static void copyDir(DirModel src, DirModel dst) {
        dst.modelType = src.modelType;
        dst.kS = src.kS;
        dst.kV = src.kV;
        dst.a = src.a;
        dst.omegaAsym = src.omegaAsym;
        dst.uBreakout = src.uBreakout;
        dst.omegaMinMoveDegS = src.omegaMinMoveDegS;
        dst.omegaMaxDegS = src.omegaMaxDegS;
        dst.rmseU = src.rmseU;
        dst.r2 = src.r2;
        dst.bic = src.bic;
        dst.fitSampleCount = src.fitSampleCount;
    }

    public double powerForSpeed(double omegaDegS) {
        return powerForSpeed(omegaDegS, 0.0);
    }

    public double powerForSpeed(double omegaDegS, double shooterRpm) {
        if (!Double.isFinite(omegaDegS) || Math.abs(omegaDegS) <= 1e-6) {
            return 0.0;
        }
        double krpm = safeKrpm(shooterRpm);
        double dkS = Math.max(0.0, kSGyroPerKrpm) * krpm;
        double dkV = Math.max(0.0, kVGyroPerKrpm) * krpm;
        DirModel d = omegaDegS >= 0.0 ? pos : neg;
        double mag = d.powerForSpeedMag(Math.abs(omegaDegS), dkS, dkV);
        return omegaDegS >= 0.0 ? mag : -mag;
    }

    public double steadySpeedForPower(double u12V) {
        return steadySpeedForPower(u12V, 0.0);
    }

    public double steadySpeedForPower(double u12V, double shooterRpm) {
        if (!Double.isFinite(u12V) || Math.abs(u12V) <= 1e-9) {
            return 0.0;
        }
        double krpm = safeKrpm(shooterRpm);
        double dkS = Math.max(0.0, kSGyroPerKrpm) * krpm;
        double dkV = Math.max(0.0, kVGyroPerKrpm) * krpm;
        DirModel d = u12V >= 0.0 ? pos : neg;
        double mag = d.steadySpeedForPowerMag(Math.abs(u12V), dkS, dkV);
        return u12V >= 0.0 ? mag : -mag;
    }

    public double localKv(double omegaDegS) {
        return localKv(omegaDegS, 0.0);
    }

    public double localKv(double omegaDegS, double shooterRpm) {
        double krpm = safeKrpm(shooterRpm);
        double dkV = Math.max(0.0, kVGyroPerKrpm) * krpm;
        DirModel d = omegaDegS >= 0.0 ? pos : neg;
        return d.localKvMag(Math.abs(omegaDegS), dkV);
    }

    public double breakoutPower(double dirSign, double shooterRpm) {
        double krpm = safeKrpm(shooterRpm);
        double dkS = Math.max(0.0, kSGyroPerKrpm) * krpm;
        return (dirSign >= 0.0 ? pos : neg).effectiveBreakout(dkS);
    }

    public double minMoveSpeed(double dirSign) {
        return (dirSign >= 0.0 ? pos : neg).omegaMinMoveDegS;
    }

    public double maxSpeed(double dirSign) {
        return Math.max(20.0, (dirSign >= 0.0 ? pos : neg).omegaMaxDegS);
    }

    public double maxSpeedSymmetric() {
        return Math.max(20.0, Math.min(pos.omegaMaxDegS, neg.omegaMaxDegS));
    }

    public double maxMinMoveSpeed() {
        return Math.max(pos.omegaMinMoveDegS, neg.omegaMinMoveDegS);
    }

    private static double safeKrpm(double shooterRpm) {
        if (!Double.isFinite(shooterRpm) || shooterRpm <= 0.0) {
            return 0.0;
        }
        return shooterRpm / 1000.0;
    }

    // =========================================================================
    // Parametric Model Competition Fitter (LINEAR vs RATIONAL via BIC)
    // =========================================================================

    /**
     * Fits a single-direction parametric feedforward model from sweep samples.
     *
     * <ol>
     *   <li>Sorts valid samples by {@code |u|} ascending.</li>
     *   <li>Detects {@code uBreakout} and {@code omegaMinMoveDegS} from the first
     *       sustained moving point ({@code |w| > 3 deg/s}).</li>
     *   <li>Fits ONLY on the moving region ({@code |w| >= omegaMinMoveDegS}) so
     *       deadband-jump actuators never hallucinate smooth sub-min creep.</li>
     *   <li>Competes {@link ModelType#LINEAR} (k=2) vs {@link ModelType#RATIONAL} (k=3)
     *       via BIC {@code n*ln(MSE) + k*ln(n)} with a 1.5% RMSE Gall's Law preference for LINEAR.</li>
     * </ol>
     */
    public static DirModel fitDirection(double[] uSamples, double[] omegaSamples) {
        DirModel out = new DirModel();
        if (uSamples == null || omegaSamples == null) {
            return out;
        }
        int rawN = Math.min(uSamples.length, omegaSamples.length);
        if (rawN == 0) {
            return out;
        }

        // Pack and sort valid finite magnitude pairs by u ascending
        double[][] pairs = new double[rawN][2];
        int valid = 0;
        for (int i = 0; i < rawN; i++) {
            double u = uSamples[i];
            double w = omegaSamples[i];
            if (Double.isFinite(u) && Double.isFinite(w)) {
                pairs[valid][0] = Math.abs(u);
                pairs[valid][1] = Math.abs(w);
                valid++;
            }
        }
        if (valid == 0) {
            return out;
        }
        double[][] sorted = Arrays.copyOf(pairs, valid);
        Arrays.sort(sorted, (p1, p2) -> Double.compare(p1[0], p2[0]));

        // Detect first sustained moving point (|w| > MOVE_DETECT_DEG_S)
        int firstMove = -1;
        for (int i = 0; i < valid; i++) {
            if (sorted[i][1] > MOVE_DETECT_DEG_S) {
                boolean sustained = (i + 1 >= valid) || (sorted[i + 1][1] > MOVE_DETECT_DEG_S);
                if (sustained) {
                    firstMove = i;
                    break;
                }
            }
        }
        if (firstMove < 0) {
            // Fallback: find highest-speed point if none exceeded threshold
            for (int i = 0; i < valid; i++) {
                if (sorted[i][1] > 0.5) {
                    firstMove = i;
                    break;
                }
            }
            if (firstMove < 0) {
                return out;
            }
        }

        double uBreakout = sorted[firstMove][0];
        double omegaMinMove = sorted[firstMove][1];
        double omegaMaxMeas = omegaMinMove;
        for (int i = firstMove; i < valid; i++) {
            if (sorted[i][1] > omegaMaxMeas) {
                omegaMaxMeas = sorted[i][1];
            }
        }

        // Collect moving-region samples strictly at or above omegaMinMove
        int movCap = valid - firstMove;
        double[] uMov = new double[movCap];
        double[] wMov = new double[movCap];
        int n = 0;
        for (int i = firstMove; i < valid; i++) {
            if (sorted[i][1] >= omegaMinMove - 1e-6 && sorted[i][1] > MOVE_DETECT_DEG_S) {
                uMov[n] = sorted[i][0];
                wMov[n] = sorted[i][1];
                n++;
            }
        }
        if (n < 2) {
            out.modelType = ModelType.LINEAR;
            out.uBreakout = uBreakout;
            out.omegaMinMoveDegS = omegaMinMove;
            out.omegaMaxDegS = Math.max(omegaMaxMeas, 20.0);
            out.kS = uBreakout;
            out.kV = Math.max(1e-5, (1.0 - uBreakout) / out.omegaMaxDegS);
            out.fitSampleCount = n;
            return out;
        }
        uMov = Arrays.copyOf(uMov, n);
        wMov = Arrays.copyOf(wMov, n);

        // Compute SST for R^2
        double uMean = 0.0;
        for (int i = 0; i < n; i++) uMean += uMov[i];
        uMean /= n;
        double sst = 0.0;
        for (int i = 0; i < n; i++) {
            double d = uMov[i] - uMean;
            sst += d * d;
        }

        // Fit Candidate 1: LINEAR (k = 2)
        DirModel candLin = fitLinear(uMov, wMov, sst);
        // Fit Candidate 2: RATIONAL (k = 3)
        DirModel candRat = (n >= 4) ? fitRational(uMov, wMov, omegaMaxMeas, sst) : null;

        // Gall's Law + BIC competition: prefer LINEAR unless RATIONAL beats BIC AND both 1.5% and noise-floor margins
        DirModel winner = candLin;
        if (candRat != null) {
            double rmseThresh = Math.max(LINEAR_GALL_PREF_FACTOR * candRat.rmseU,
                    candRat.rmseU + LINEAR_NOISE_FLOOR_U);
            boolean ratBeatsRmseMargin = candLin.rmseU > rmseThresh;
            boolean ratBeatsBic = candRat.bic < candLin.bic;
            if (ratBeatsRmseMargin && ratBeatsBic) {
                winner = candRat;
            }
        }

        winner.uBreakout = uBreakout;
        winner.omegaMinMoveDegS = omegaMinMove;
        winner.fitSampleCount = n;

        // Compute omegaMaxDegS at u = 1.0 (honoring measured max if sweep reached near 1.0)
        double uMaxMeas = uMov[n - 1];
        double modelMaxAt1 = winner.steadySpeedForPowerMag(1.0, 0.0, 0.0);
        if (uMaxMeas >= 0.90) {
            winner.omegaMaxDegS = Math.max(omegaMaxMeas, 20.0);
        } else {
            winner.omegaMaxDegS = Math.max(omegaMaxMeas, clamp(modelMaxAt1, 20.0, omegaMaxMeas * 2.5));
        }
        return winner;
    }

    /** Closed-form OLS for u = c0 + c1 * x with non-negative constraints c0 >= 0, c1 > 0. */
    private static double[] olsNonNeg(double[] x, double[] y) {
        int n = x.length;
        double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
        for (int i = 0; i < n; i++) {
            sx += x[i];
            sy += y[i];
            sxx += x[i] * x[i];
            sxy += x[i] * y[i];
        }
        double den = n * sxx - sx * sx;
        double c0, c1;
        if (Math.abs(den) < 1e-18) {
            c0 = Math.max(0.0, sy / n);
            c1 = 1e-6;
        } else {
            c1 = (n * sxy - sx * sy) / den;
            c0 = (sy - c1 * sx) / n;
            if (c0 < 0.0) {
                c0 = 0.0;
                c1 = sxx > 1e-18 ? (sxy / sxx) : 1e-6;
            }
        }
        if (!Double.isFinite(c1) || c1 <= 1e-12) {
            c1 = 1e-12;
        }
        if (!Double.isFinite(c0) || c0 < 0.0) {
            c0 = 0.0;
        }
        double sse = 0.0;
        for (int i = 0; i < n; i++) {
            double err = y[i] - (c0 + c1 * x[i]);
            sse += err * err;
        }
        return new double[]{c0, c1, sse};
    }

    private static DirModel fitLinear(double[] u, double[] w, double sst) {
        int n = u.length;
        double[] res = olsNonNeg(w, u);
        DirModel m = new DirModel();
        m.modelType = ModelType.LINEAR;
        m.kS = res[0];
        m.kV = Math.max(1e-6, res[1]);
        populateMetrics(m, res[2], n, 2, sst);
        return m;
    }

    private static DirModel fitRational(double[] u, double[] w, double wMax, double sst) {
        int n = u.length;
        double[] z = new double[n];
        double bestSse = Double.POSITIVE_INFINITY;
        double bestDelta = 0.15, bestKS = 0.05, bestA = 0.05;

        // Coarse log-spaced grid: omegaAsym = wMax * (1 + delta), delta in [0.004, 5.0]
        double logLo = Math.log(0.004);
        double logHi = Math.log(5.0);
        for (int i = 0; i <= 55; i++) {
            double delta = Math.exp(logLo + (logHi - logLo) * i / 55.0);
            double asym = wMax * (1.0 + delta);
            for (int j = 0; j < n; j++) z[j] = w[j] / (asym - w[j]);
            double[] res = olsNonNeg(z, u);
            if (res[2] < bestSse) {
                bestSse = res[2];
                bestDelta = delta;
                bestKS = res[0];
                bestA = res[1];
            }
        }
        // Fine grid around bestDelta
        double fLo = Math.max(0.002, bestDelta * 0.65);
        double fHi = Math.min(6.0, bestDelta * 1.50);
        double lLo = Math.log(fLo);
        double lHi = Math.log(fHi);
        for (int i = 0; i <= 30; i++) {
            double delta = Math.exp(lLo + (lHi - lLo) * i / 30.0);
            double asym = wMax * (1.0 + delta);
            for (int j = 0; j < n; j++) z[j] = w[j] / (asym - w[j]);
            double[] res = olsNonNeg(z, u);
            if (res[2] < bestSse) {
                bestSse = res[2];
                bestDelta = delta;
                bestKS = res[0];
                bestA = res[1];
            }
        }

        DirModel m = new DirModel();
        m.modelType = ModelType.RATIONAL;
        m.kS = bestKS;
        m.a = bestA;
        m.omegaAsym = wMax * (1.0 + bestDelta);
        populateMetrics(m, bestSse, n, 3, sst);
        return m;
    }

    private static void populateMetrics(DirModel m, double sse, int n, int k, double sst) {
        double mse = Math.max(sse / Math.max(1, n), 1e-12);
        m.rmseU = Math.sqrt(Math.max(0.0, sse / Math.max(1, n)));
        m.bic = n * Math.log(mse) + k * Math.log(Math.max(2, n));
        m.r2 = (sst > 1e-12) ? (1.0 - sse / sst) : 1.0;
    }

    private static double clamp(double v, double lo, double hi) {
        if (v < lo) return lo;
        if (v > hi) return hi;
        return v;
    }
}
