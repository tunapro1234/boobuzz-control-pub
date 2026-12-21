/*
 * REFERENCE CODE ONLY — Team #25577 TeamCode integration, requires FTC SDK / Pedro Pathing / RobotConstants.
 * For standalone pure-Java 8 runtime & generator, use shot-engine/java/{ShotTableM7,ShotTableGen,BucketShotSolver}.java.
 */
package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Hood;

/**
 * Kapali-form 2D balistik cozucu (c_d = 0 vakum modeli).
 * Verilen yatay mesafe d (inc) icin hedef agiz penceresine on taraftan giren,
 * fiziksel giris acisi ve RPM sinirlarina uyan, en genis RPM toleransli
 * (rpmMax - rpmMin) / 2 degerini veren (hood, rpm) ciftini bulur.
 *
 * Sicak dongude sifir heap allocation ile calisir (hood adimlarinin trigonometrisi
 * yalnizca katsayilar degistiginde bir kez hesaplanir).
 */
public final class ShotPhysics {
    private ShotPhysics() { }

    public static final double IN_TO_M = 0.0254;
    public static final double M_TO_IN = 1.0 / IN_TO_M;
    public static final double G_MPS2 = 9.81;

    public static final double D_MIN_IN = 15.0;
    public static final double D_MAX_IN = 160.0;
    public static final double MIN_ENTRY_DEG = -45.0;

    private static final double TARGET_ENTRY_DEG = -10.0;
    private static final double PREFERRED_MAX_RPM = 1950.0;
    private static final double HOOD_STEP = 0.01;
    private static final double BOUND_SCAN_STEP_IN = 0.5;
    private static final double MAX_AIM_BIAS = 0.85;

    /** Sifir allocation icin yeniden kullanilabilen cozum yapisi. */
    public static final class Result {
        public double distIn;
        public double hood;
        public double rpm;       // rpmMid + clamp(physAimBias, -0.85, 0.85) * tol (burst dusus payi icin ust yari hedefi)
        public double rpmCenter; // s_mouth = 0 (tam agiz ortasi) RPM
        public double rpmMin;
        public double rpmMax;
        public double rpmTol;    // 0.5 * (rpmMax - rpmMin)
        public double entryDeg;  // hedef duzlemine giris acisi (+ yukari, - asagi)
        public double launchDeg;
        public boolean clamped;
    }

    static final class Config {
        final double kv;
        final double kvHoodSlope;
        final double theta0Deg;
        final double thetaSlopeDeg;
        final double launchZIn;
        final double marginIn;
        final double maxEntryDeg;
        final double rawAimBias;
        final double aimBias;
        final double mouthBottomZIn;
        final double mouthApexIn;
        final double hiveTiltDeg;
        final double hoodMin;
        final double hoodMax;
        final double maxRpm;

        final double sinTilt;
        final double cosTilt;
        final double cotTilt;
        final double zTargetIn;
        final double halfSpanIn;

        final double[] hoodVals;
        final double[] cosTheta;
        final double[] tanTheta;
        final double[] launchDegs;
        final double[] invKvPerHood;

        final boolean hasValidRange;
        final double minValidDistIn;
        final double maxValidDistIn;

        Config(double kv, double kvHoodSlope, double theta0Deg, double thetaSlopeDeg, double launchZIn,
               double marginIn, double maxEntryDeg, double rawAimBias, double mouthBottomZIn,
               double mouthApexIn, double hiveTiltDeg, double hoodMin,
               double hoodMax, double maxRpm) {
            this.kv = kv;
            this.kvHoodSlope = kvHoodSlope;
            this.theta0Deg = theta0Deg;
            this.thetaSlopeDeg = thetaSlopeDeg;
            this.launchZIn = launchZIn;
            this.marginIn = marginIn;
            this.maxEntryDeg = maxEntryDeg;
            this.rawAimBias = rawAimBias;
            this.aimBias = Double.isFinite(rawAimBias)
                    ? Math.max(-MAX_AIM_BIAS, Math.min(MAX_AIM_BIAS, rawAimBias))
                    : 0.0;
            this.mouthBottomZIn = mouthBottomZIn;
            this.mouthApexIn = mouthApexIn;
            this.hiveTiltDeg = hiveTiltDeg;
            this.hoodMin = hoodMin;
            this.hoodMax = hoodMax;
            this.maxRpm = maxRpm;

            double tiltRad = Math.toRadians(hiveTiltDeg);
            this.sinTilt = Math.sin(tiltRad);
            this.cosTilt = Math.cos(tiltRad);
            this.cotTilt = Math.abs(this.sinTilt) > 1e-9 ? (this.cosTilt / this.sinTilt) : 1e9;
            this.zTargetIn = mouthBottomZIn + 0.5 * mouthApexIn * this.cosTilt;
            this.halfSpanIn = Math.max(0.5, 0.5 * mouthApexIn - Math.max(0.0, marginIn));

            double loH = Math.min(hoodMin, hoodMax);
            double hiH = Math.max(hoodMin, hoodMax);
            int count = Math.max(1, (int) Math.floor((hiH - loH) / HOOD_STEP + 1e-9) + 1);
            this.hoodVals = new double[count];
            this.cosTheta = new double[count];
            this.tanTheta = new double[count];
            this.launchDegs = new double[count];
            this.invKvPerHood = new double[count];
            for (int i = 0; i < count; i++) {
                double h = Math.min(hiH, Math.round((loH + i * HOOD_STEP) * 1000.0) / 1000.0);
                double lDeg = theta0Deg + thetaSlopeDeg * h;
                double th = Math.toRadians(lDeg);
                double kvEff = kv * (1.0 + kvHoodSlope * h);
                this.hoodVals[i] = h;
                this.launchDegs[i] = lDeg;
                this.cosTheta[i] = Math.cos(th);
                this.tanTheta[i] = Math.tan(th);
                this.invKvPerHood[i] = (kvEff > 1e-6 && Double.isFinite(kvEff)) ? (M_TO_IN / kvEff) : Double.NaN;
            }

            Result probe = new Result();
            double minD = Double.NaN;
            double maxD = Double.NaN;
            for (double d = D_MIN_IN; d <= D_MAX_IN + 1e-9; d += BOUND_SCAN_STEP_IN) {
                if (solveExact(this, d, probe)) {
                    if (Double.isNaN(minD)) minD = d;
                    maxD = d;
                }
            }
            this.hasValidRange = !Double.isNaN(minD);
            this.minValidDistIn = this.hasValidRange ? minD : D_MIN_IN;
            this.maxValidDistIn = this.hasValidRange ? maxD : D_MAX_IN;
        }

        boolean matches(double kv, double kvHoodSlope, double theta0Deg, double thetaSlopeDeg, double launchZIn,
                        double marginIn, double maxEntryDeg, double rawAimBias, double mouthBottomZIn,
                        double mouthApexIn, double hiveTiltDeg, double hoodMin,
                        double hoodMax, double maxRpm) {
            return this.kv == kv
                    && Double.compare(this.kvHoodSlope, kvHoodSlope) == 0
                    && this.theta0Deg == theta0Deg
                    && this.thetaSlopeDeg == thetaSlopeDeg
                    && this.launchZIn == launchZIn
                    && this.marginIn == marginIn
                    && this.maxEntryDeg == maxEntryDeg
                    && Double.compare(this.rawAimBias, rawAimBias) == 0
                    && this.mouthBottomZIn == mouthBottomZIn
                    && this.mouthApexIn == mouthApexIn
                    && this.hiveTiltDeg == hiveTiltDeg
                    && this.hoodMin == hoodMin
                    && this.hoodMax == hoodMax
                    && this.maxRpm == maxRpm;
        }
    }

    private static volatile Config cachedConfig;

    static Config currentConfig() {
        double kv = ShotTable.physKv;
        double kvHoodSlope = ShotTable.physKvHoodSlope;
        double th0 = ShotTable.physTheta0Deg;
        double slope = ShotTable.physThetaSlopeDeg;
        double z0 = ShotTable.physLaunchZIn;
        double margin = ShotTable.physMarginIn;
        double maxEnt = ShotTable.physMaxEntryDeg;
        double aimBias = ShotTable.physAimBias;
        double mbz = FieldGeom.mouthBottomZIn;
        double ma = FieldGeom.mouthApexIn;
        double tilt = FieldGeom.hiveTiltDeg;
        double rawMin = Double.isFinite(Hood.hoodMin) ? Hood.hoodMin : RobotConstants.HOOD_MIN;
        double rawMax = Double.isFinite(Hood.hoodMax) ? Hood.hoodMax : RobotConstants.HOOD_MAX;
        double hMin = Math.min(rawMin, rawMax);
        double hMax = Math.max(rawMin, rawMax);
        double maxRpm = RobotConstants.SHOOTER_MAX_RPM;

        Config c = cachedConfig;
        if (c != null && c.matches(kv, kvHoodSlope, th0, slope, z0, margin, maxEnt, aimBias, mbz, ma, tilt, hMin, hMax, maxRpm)) {
            return c;
        }
        synchronized (ShotPhysics.class) {
            c = cachedConfig;
            if (c != null && c.matches(kv, kvHoodSlope, th0, slope, z0, margin, maxEnt, aimBias, mbz, ma, tilt, hMin, hMax, maxRpm)) {
                return c;
            }
            c = new Config(kv, kvHoodSlope, th0, slope, z0, margin, maxEnt, aimBias, mbz, ma, tilt, hMin, hMax, maxRpm);
            cachedConfig = c;
            return c;
        }
    }

    /** Verilen mesafe d (inc) icin yeni Result nesnesi dondurur (test/diagnostik icin). */
    public static Result solve(double distIn) {
        Result r = new Result();
        solveInto(distIn, r);
        return r;
    }

    /**
     * Verilen mesafe d (inc) icin sifir allocation ile en genis RPM toleransli cozumu
     * {@code out} icine yazar. Gecerli cozum yoksa en yakin gecerli sinira kirpar (clamped=true).
     */
    public static void solveInto(double distIn, Result out) {
        Config cfg = currentConfig();
        double dQuery = distIn;
        boolean clamped = false;

        if (Double.isNaN(dQuery) || dQuery <= 0.0) {
            dQuery = cfg.minValidDistIn;
            clamped = true;
        } else if (Double.isInfinite(dQuery)) {
            dQuery = cfg.maxValidDistIn;
            clamped = true;
        } else {
            if (dQuery < D_MIN_IN) {
                dQuery = D_MIN_IN;
                clamped = true;
            } else if (dQuery > D_MAX_IN) {
                dQuery = D_MAX_IN;
                clamped = true;
            }
        }

        if (solveExact(cfg, dQuery, out)) {
            out.clamped = clamped;
            return;
        }

        clamped = true;
        if (cfg.hasValidRange) {
            double dBound = dQuery < cfg.minValidDistIn ? cfg.minValidDistIn : cfg.maxValidDistIn;
            if (solveExact(cfg, dBound, out)) {
                out.clamped = true;
                return;
            }
        }

        // Acil durum yedegi (parametreler fiziksel olarak tamamen gecersizse)
        out.distIn = dQuery;
        out.hood = 0.5 * (cfg.hoodMin + cfg.hoodMax);
        out.rpm = 1400.0;
        out.rpmCenter = 1400.0;
        out.rpmMin = 1350.0;
        out.rpmMax = 1450.0;
        out.rpmTol = 50.0;
        out.entryDeg = TARGET_ENTRY_DEG;
        out.launchDeg = cfg.theta0Deg + cfg.thetaSlopeDeg * out.hood;
        out.clamped = true;
    }

    private static boolean solveExact(Config cfg, double dIn, Result out) {
        if (cfg.kv <= 1e-6 || !Double.isFinite(cfg.kv) || !Double.isFinite(cfg.kvHoodSlope)) return false;

        double bestScore = -1e18;
        boolean found = false;
        double bestHood = 0.0;
        double bestRpmMid = 0.0;
        double bestRpmCenter = 0.0;
        double bestRpmMin = 0.0;
        double bestRpmMax = 0.0;
        double bestTol = 0.0;
        double bestEntryDeg = 0.0;
        double bestLaunchDeg = 0.0;

        double sLo = -cfg.halfSpanIn;
        double sHi = cfg.halfSpanIn;

        double xLoM = (dIn + sLo * cfg.sinTilt) * IN_TO_M;
        double xCenM = dIn * IN_TO_M;
        double xHiM = (dIn + sHi * cfg.sinTilt) * IN_TO_M;
        if (xLoM <= 1e-6 || xCenM <= 1e-6 || xHiM <= 1e-6) return false;

        double dzLoM = (cfg.zTargetIn + sLo * cfg.cosTilt - cfg.launchZIn) * IN_TO_M;
        double dzCenM = (cfg.zTargetIn - cfg.launchZIn) * IN_TO_M;
        double dzHiM = (cfg.zTargetIn + sHi * cfg.cosTilt - cfg.launchZIn) * IN_TO_M;

        double maxEnt = Math.max(MIN_ENTRY_DEG, cfg.maxEntryDeg);

        int n = cfg.hoodVals.length;
        for (int i = 0; i < n; i++) {
            double invKv = cfg.invKvPerHood[i];
            if (!Double.isFinite(invKv)) continue;
            double cosTh = cfg.cosTheta[i];
            if (cosTh <= 1e-9) continue;
            double tanTh = cfg.tanTheta[i];
            double invTwoCos2 = 1.0 / (2.0 * cosTh * cosTh);

            double denomLo = xLoM * tanTh - dzLoM;
            double denomCen = xCenM * tanTh - dzCenM;
            double denomHi = xHiM * tanTh - dzHiM;
            if (denomLo <= 1e-9 || denomCen <= 1e-9 || denomHi <= 1e-9) continue;

            double tanEntLo = 2.0 * dzLoM / xLoM - tanTh;
            double tanEntCen = 2.0 * dzCenM / xCenM - tanTh;
            double tanEntHi = 2.0 * dzHiM / xHiM - tanTh;
            if (tanEntLo >= cfg.cotTilt - 1e-9
                    || tanEntCen >= cfg.cotTilt - 1e-9
                    || tanEntHi >= cfg.cotTilt - 1e-9) {
                continue;
            }

            double entryDeg = Math.toDegrees(Math.atan(tanEntCen));
            if (entryDeg < MIN_ENTRY_DEG || entryDeg > maxEnt) continue;

            double v0Lo = Math.sqrt(G_MPS2 * xLoM * xLoM * invTwoCos2 / denomLo);
            double v0Cen = Math.sqrt(G_MPS2 * xCenM * xCenM * invTwoCos2 / denomCen);
            double v0Hi = Math.sqrt(G_MPS2 * xHiM * xHiM * invTwoCos2 / denomHi);

            double rpmMin = v0Lo * invKv;
            double rpmCen = v0Cen * invKv;
            double rpmMax = v0Hi * invKv;
            if (rpmMin > rpmMax || rpmMax > cfg.maxRpm) continue;

            double rpmMid = 0.5 * (rpmMin + rpmMax);
            double tol = 0.5 * (rpmMax - rpmMin);

            // Burst dayanimi: tol maksimizasyonu baskin; yumusak karesel giris cezasi hood(d) sicramasini onler
            double dEnt = entryDeg - TARGET_ENTRY_DEG;
            double entryPen = 0.008 * dEnt * dEnt;
            double ascPen = entryDeg > 0.0 ? (0.06 * entryDeg * entryDeg) : 0.0;
            double rpmPen = 0.03 * Math.max(0.0, rpmMid - 1100.0);
            if (rpmMid > PREFERRED_MAX_RPM) {
                rpmPen += 200.0 + 0.5 * (rpmMid - PREFERRED_MAX_RPM);
            }
            double score = tol - entryPen - ascPen - rpmPen;

            if (!found || score > bestScore) {
                found = true;
                bestScore = score;
                bestHood = cfg.hoodVals[i];
                bestRpmMid = rpmMid;
                bestRpmCenter = rpmCen;
                bestRpmMin = rpmMin;
                bestRpmMax = rpmMax;
                bestTol = tol;
                bestEntryDeg = entryDeg;
                bestLaunchDeg = cfg.launchDegs[i];
            }
        }

        if (!found) return false;

        out.distIn = dIn;
        out.hood = bestHood;
        out.rpm = Math.min(bestRpmMax, Math.max(bestRpmMin, bestRpmMid + cfg.aimBias * bestTol));
        out.rpmCenter = bestRpmCenter;
        out.rpmMin = bestRpmMin;
        out.rpmMax = bestRpmMax;
        out.rpmTol = bestTol;
        out.entryDeg = bestEntryDeg;
        out.launchDeg = bestLaunchDeg;
        out.clamped = false;
        return true;
    }
}
