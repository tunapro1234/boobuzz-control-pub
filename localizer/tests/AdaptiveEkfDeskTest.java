package org.firstinspires.ftc.teamcode.localizers;

import java.util.Locale;

/**
 * Pure-Java 8 zero-Gradle verification suite for PoseGuard + AdaptiveEkf.
 * Compiles and runs with only a standard JDK (no FTC SDK, Android, or Pedro Pathing jars needed).
 *
 * Covers:
 *   1. PoseGuard: (0,0,0) I2C dropout rejection & coasting, 3-sample mutual confirm, stale BAD_READ,
 *      coast timeout -> LOST, reboot latch, setPose verification & rewrite request.
 *   2. AdaptiveEkf: SE(2) delta prediction in EKF heading frame, 64-entry latency compensation at
 *      50 in/s / 60 ms, pre-reset frame rejection.
 *   3. 3-Channel Adaptive Q Inflation: Ch1 COAST/LOST, Ch2 80 ms kinematic impact detector + cooldown,
 *      Ch3 single-outlier rejection & 2-frame mutual-agreement moving CUSUM under +25"/+45 deg error.
 *   4. 4-Factor Adaptive Limelight R scaling: tag count (1/2/3+), tag distance, camera edge/corner
 *      fraction, and ~150 ms exponentially-decayed recent linear & angular speed.
 *   5. 1-Tag M3g heading invariance under strong non-zero cross-covariance P[0][2]/P[1][2].
 *   6. Production allowExternalReset=false offset preservation & 10,000-step adversarial NaN/Inf stress.
 */
public final class AdaptiveEkfDeskTest {
    private static final double CENTER = 72.0;
    private static final double WALL_MIN = 1.5;
    private static final double WALL_MAX = 142.5;
    private static final double ROT_DEG = -90.0;
    private static final double M_TO_IN = AdaptiveEkf.M_TO_IN;

    // Synthetic HIVE tag world centroid in FTC frame (m) for M3g basis synthesis
    private static final double TAG_FTC_X_M = -0.340;
    private static final double TAG_FTC_Y_M = -0.206;

    private static int passed = 0;
    private static int failed = 0;

    private static void check(boolean ok, String msg) {
        if (ok) {
            passed++;
            System.out.println("  [PASS] " + msg);
        } else {
            failed++;
            System.out.println("  [FAIL] " + msg);
        }
    }

    /** Synthesizes M3g robot-space vector (meanFwdM, meanLeftM) for a robot at Pedro (xIn, yIn, hdgDeg). */
    private static double[] synthM3gVec(double xIn, double yIn, double hdgDeg) {
        // For ftcRotDeg = -90: xPedro = 72 + yFtc*M_TO_IN, yPedro = 72 - xFtc*M_TO_IN
        double robFtcX = (CENTER - yIn) / M_TO_IN;
        double robFtcY = (xIn - CENTER) / M_TO_IN;
        double ftcYaw = Math.toRadians(hdgDeg - ROT_DEG);
        double cy = Math.cos(ftcYaw), sy = Math.sin(ftcYaw);
        double dx = TAG_FTC_X_M - robFtcX;
        double dy = TAG_FTC_Y_M - robFtcY;
        double fwd = cy * dx + sy * dy;
        double left = -sy * dx + cy * dy;
        return new double[] {fwd, left};
    }

    private static double wrapDeg(double d) {
        return Math.toDegrees(AdaptiveEkf.wrapRad(Math.toRadians(d)));
    }

    public static void main(String[] args) {
        System.out.println("=== AdaptiveEkf & PoseGuard Pure-Java Verification Suite ===\n");

        // 1. PoseGuard unit tests
        System.out.println("[1] PoseGuard I2C Glitch, Coasting, Confirm & setPose Verification");
        PoseGuard pg = new PoseGuard();
        pg.setField(WALL_MIN, WALL_MAX);
        long tNs = 1_000_000_000L;
        pg.update(40.0, 40.0, 0.0, 25.0, 0.0, 0.0, PoseGuard.READY, tNs);
        check(pg.state() == PoseGuard.State.OK && pg.valid() && Math.abs(pg.x() - 40.0) < 1e-9,
                "initial READY sample locks PoseGuard OK");

        // Exact (0,0,0) NOT_READY I2C dropout -> COAST (extrapolated by 25 in/s * 0.02 s = 40.5")
        tNs += 20_000_000L;
        pg.update(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.NOT_READY, tNs);
        check(pg.state() == PoseGuard.State.COAST && (pg.rejectBits() & PoseGuard.R_ORIGIN) != 0
                        && Math.abs(pg.x() - 40.5) < 0.05,
                String.format(Locale.US, "(0,0,0) dropout rejected into COAST (x=%.2f\", bits=%d)", pg.x(), pg.rejectBits()));

        // 3 consecutive mutually consistent clean samples required to return to OK
        tNs += 20_000_000L;
        pg.update(41.0, 40.0, 0.0, 25.0, 0.0, 0.0, PoseGuard.READY, tNs);
        boolean after1 = (pg.state() == PoseGuard.State.COAST && (pg.rejectBits() & PoseGuard.R_UNCONFIRMED) != 0);
        tNs += 20_000_000L;
        pg.update(41.5, 40.0, 0.0, 25.0, 0.0, 0.0, PoseGuard.READY, tNs);
        boolean after2 = (pg.state() == PoseGuard.State.COAST && (pg.rejectBits() & PoseGuard.R_UNCONFIRMED) != 0);
        tNs += 20_000_000L;
        pg.update(42.0, 40.0, 0.0, 25.0, 0.0, 0.0, PoseGuard.READY, tNs);
        check(after1 && after2 && pg.state() == PoseGuard.State.OK && Math.abs(pg.x() - 42.0) < 1e-9,
                "3-sample mutual confirmation re-locks cleanly without force-accept");

        // Frozen BAD_READ repeat -> STALE, then timeout > coastSec -> LOST
        tNs += 20_000_000L;
        pg.update(42.0, 40.0, 0.0, 25.0, 0.0, 0.0, PoseGuard.BAD_READ, tNs);
        boolean staleOk = (pg.state() == PoseGuard.State.STALE && pg.valid());
        tNs += 400_000_000L;
        pg.update(42.0, 40.0, 0.0, 25.0, 0.0, 0.0, PoseGuard.BAD_READ, tNs);
        check(staleOk && pg.state() == PoseGuard.State.LOST && !pg.valid(),
                "BAD_READ repeat enters STALE then LOST after coastSec (0.35 s)");

        // setPose verification & rewrite request on stale hardware Pose
        pg.reset(50.0, 60.0, Math.toRadians(30.0), tNs);
        boolean rwSeen = false;
        for (int k = 1; k <= 3; k++) {
            tNs += 20_000_000L;
            pg.update(42.0, 40.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.READY, tNs);
            if (pg.rewriteNeeded()) rwSeen = true;
        }
        check(rwSeen, "setPose verification flags rewriteNeeded() after 3 mismatched READY reads");
        pg.rewritten(tNs);
        tNs += 20_000_000L;
        pg.update(50.2, 59.9, Math.toRadians(30.3), 0.0, 0.0, 0.0, PoseGuard.READY, tNs);
        check(pg.state() == PoseGuard.State.OK && !pg.rewriteNeeded(),
                "setPose rewrite confirms cleanly on matching READY read");

        // 2. SE(2) predict + latency compensation + pre-reset rejection
        System.out.println("\n[2] SE(2) Predict, 64-Entry Latency Compensation & Pre-Reset Rejection");
        AdaptiveEkf latEkf = new AdaptiveEkf();
        latEkf.resetPose(20.0, 30.0, 0.0, 0.0);
        double t = 0.0;
        for (int i = 1; i <= 30; i++) {
            t = i * 0.02;
            latEkf.predict(t, 20.0 + 50.0 * t, 30.0, 0.0, 50.0, 0.0, 0.0, PoseGuard.State.OK);
        }
        double trueXNow = 20.0 + 50.0 * t;
        double trueXCap = 20.0 + 50.0 * (t - 0.060); // 35 + 15 + 5 + 5ms extra = 60 ms
        double[] mvLat = synthM3gVec(trueXCap, 30.0, 0.0);
        boolean latAcc = latEkf.updateVision(t, 2, 2, 5.0, 35.0, 15.0, 2.0, 0.25,
                true, trueXCap, 30.0, 0.0, true, TAG_FTC_X_M, TAG_FTC_Y_M, mvLat[0], mvLat[1],
                ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
        check(latAcc && Math.abs(latEkf.x() - trueXNow) < 0.05 && latEkf.lastJumpIn() < 0.05,
                String.format(Locale.US, "60 ms latency compensation at 50 in/s: err=%.4f\", jump=%.4f\"",
                        Math.abs(latEkf.x() - trueXNow), latEkf.lastJumpIn()));

        AdaptiveEkf preEkf = new AdaptiveEkf();
        preEkf.resetPose(50.0, 50.0, 0.0, 10.00);
        preEkf.predict(10.02, 50.0, 50.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.State.OK);
        double[] mvPre = synthM3gVec(52.0, 50.0, 0.0);
        // Latency 40 + 15 + 10 + 5 = 70 ms -> tCap = 9.95 < 10.00 - 0.005 -> MUST reject
        boolean preAcc = preEkf.updateVision(10.02, 2, 2, 10.0, 40.0, 15.0, 2.0, 0.2,
                true, 52.0, 50.0, 0.0, true, TAG_FTC_X_M, TAG_FTC_Y_M, mvPre[0], mvPre[1],
                ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
        check(!preAcc && preEkf.updatesRejected() == 1 && Math.abs(preEkf.x() - 50.0) < 1e-9,
                "pre-reset frame (tCap < histT[oldest] - 5 ms) rejected cleanly");

        // 3. 3-Channel Adaptive Q Inflation (Ch1 COAST/LOST, Ch2 80ms Impact, Ch3 Moving CUSUM)
        System.out.println("\n[3] 3-Channel Adaptive Covariance Inflation (COAST/LOST, Impact, Moving CUSUM)");
        AdaptiveEkf ch1 = new AdaptiveEkf();
        ch1.resetPose(40.0, 40.0, 0.0, 0.0);
        ch1.predict(0.02, 40.0, 40.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.State.OK);
        ch1.predict(0.04, 40.0, 40.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.State.COAST);
        double sigCoast = ch1.sigmaXyIn();
        ch1.predict(0.06, 40.0, 40.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.State.LOST);
        double sigLost = ch1.sigmaXyIn();
        check(sigCoast > 2.5 && sigCoast <= 4.501 && sigLost > 15.0 && ch1.coastTriggers() == 2,
                String.format(Locale.US, "Ch1 COAST/LOST inflation: coast=%.2f\" (<=4.5\"), lost=%.2f\" (>15\")",
                        sigCoast, sigLost));

        AdaptiveEkf ch2 = new AdaptiveEkf();
        ch2.resetPose(40.0, 40.0, 0.0, 0.0);
        for (int i = 1; i <= 10; i++) {
            ch2.predict(i * 0.02, 40.0 + 0.5 * i, 40.0, 0.0, 25.0, 0.0, 0.0, PoseGuard.State.OK);
        }
        int impBefore = ch2.impactTriggers();
        ch2.predict(0.22, 45.0, 40.0, 0.0, -25.0, 0.0, 0.0, PoseGuard.State.OK); // ~625 in/s^2 > 480
        int impAfter = ch2.impactTriggers();
        ch2.predict(0.24, 45.0, 40.0, 0.0, +35.0, 0.0, 0.0, PoseGuard.State.OK); // within 0.4 s cooldown
        check(impBefore == 0 && impAfter == 1 && ch2.impactTriggers() == 1 && ch2.sigmaXyIn() <= 4.501,
                String.format(Locale.US, "Ch2 80 ms impact detector: smooth=%d, spike=%d, cooldown=%d, sig=%.2f\"",
                        impBefore, impAfter, ch2.impactTriggers(), ch2.sigmaXyIn()));

        // Ch3: Single 30"/60 deg outlier rejected, then 2-frame mutual-agreement moving CUSUM (+25"/+45 deg @ 35 in/s)
        AdaptiveEkf ch3 = new AdaptiveEkf();
        ch3.resetPose(40.0, 40.0, 0.0, 0.0);
        for (int i = 1; i <= 10; i++) {
            ch3.predict(i * 0.02, 40.0, 40.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.State.OK);
        }
        double[] mvOut = synthM3gVec(70.0, 40.0, 60.0);
        boolean outAcc = ch3.updateVision(0.22, 2, 2, 0.0, 10.0, 5.0, 2.0, 0.2,
                true, 70.0, 40.0, Math.toRadians(60.0), true, TAG_FTC_X_M, TAG_FTC_Y_M, mvOut[0], mvOut[1],
                ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
        check(!outAcc && ch3.cusumTriggers() == 0 && Math.hypot(ch3.x() - 40.0, ch3.y() - 40.0) < 0.01,
                "single 30\"/60 deg outlier rejected 100% (0 CUSUM, pose untouched)");

        double tBase = 1.10;
        double trueX1 = 65.0, trueY1 = 40.0, trueH = 45.0;
        for (int i = 0; i < 6; i++) {
            ch3.predict(tBase + i * 0.02, 40.0 + 35.0 * (i * 0.02), 40.0, 0.0, 35.0, 0.0, 0.0, PoseGuard.State.OK);
        }
        double tx1 = trueX1 + 35.0 * 0.08 * Math.cos(Math.toRadians(trueH));
        double ty1 = trueY1 + 35.0 * 0.08 * Math.sin(Math.toRadians(trueH));
        double[] mvC1 = synthM3gVec(tx1, ty1, trueH);
        boolean c1Acc = ch3.updateVision(tBase + 0.10, 2, 2, 0.0, 10.0, 5.0, 2.0, 0.2,
                true, tx1, ty1, Math.toRadians(trueH), true, TAG_FTC_X_M, TAG_FTC_Y_M, mvC1[0], mvC1[1],
                ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
        for (int i = 6; i <= 9; i++) {
            ch3.predict(tBase + i * 0.02, 40.0 + 35.0 * (i * 0.02), 40.0, 0.0, 35.0, 0.0, 0.0, PoseGuard.State.OK);
        }
        double tx2 = trueX1 + 35.0 * 0.16 * Math.cos(Math.toRadians(trueH));
        double ty2 = trueY1 + 35.0 * 0.16 * Math.sin(Math.toRadians(trueH));
        double txNow = trueX1 + 35.0 * 0.18 * Math.cos(Math.toRadians(trueH));
        double tyNow = trueY1 + 35.0 * 0.18 * Math.sin(Math.toRadians(trueH));
        double[] mvC2 = synthM3gVec(tx2, ty2, trueH);
        boolean c2Acc = ch3.updateVision(tBase + 0.18, 2, 2, 0.0, 10.0, 5.0, 2.0, 0.2,
                true, tx2, ty2, Math.toRadians(trueH), true, TAG_FTC_X_M, TAG_FTC_Y_M, mvC2[0], mvC2[1],
                ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
        double errCusXy = Math.hypot(ch3.x() - txNow, ch3.y() - tyNow);
        double errCusH = Math.abs(wrapDeg(ch3.headingDeg() - trueH));
        check(!c1Acc && c2Acc && ch3.cusumTriggers() == 1 && errCusXy < 1.5 && errCusH < 1.5,
                String.format(Locale.US, "Ch3 moving CUSUM (+25\"/+45 deg @ 35 in/s): err=%.2f\"/%.2f deg",
                        errCusXy, errCusH));

        // 4. 4-Factor Adaptive Limelight R Scaling
        System.out.println("\n[4] 4-Factor Adaptive Limelight R Scaling");
        double r1 = AdaptiveEkf.baseTagSigmaXyIn(1), r2 = AdaptiveEkf.baseTagSigmaXyIn(2), r3 = AdaptiveEkf.baseTagSigmaXyIn(3);
        double rh2 = AdaptiveEkf.baseTagSigmaHdgDeg(2), rh3 = AdaptiveEkf.baseTagSigmaHdgDeg(3);
        check(r1 > r2 && r2 > r3 && rh2 > rh3,
                String.format(Locale.US, "Factor 1 (tag count): 1t=%.2f\" > 2t=%.2f\" > 3t=%.2f\"; hdg 2t=%.1f > 3t=%.1f deg",
                        r1, r2, r3, rh2, rh3));

        double d12 = AdaptiveEkf.distanceNoiseFactor(1.2), d25 = AdaptiveEkf.distanceNoiseFactor(2.5),
                d40 = AdaptiveEkf.distanceNoiseFactor(4.0), dCap = AdaptiveEkf.distanceNoiseFactor(10.0);
        check(AdaptiveEkf.distanceNoiseFactor(-1.0) == 1.0 && d12 == 1.0 && d25 > d12 && d40 > d25
                        && dCap == AdaptiveEkf.R_DIST_MAX_FAC,
                String.format(Locale.US, "Factor 2 (distance): 1.2m=%.2fx, 2.5m=%.2fx, 4.0m=%.2fx, cap=%.2fx",
                        d12, d25, d40, dCap));

        double e30 = AdaptiveEkf.edgeNoiseFactor(0.30), e90 = AdaptiveEkf.edgeNoiseFactor(0.90),
                e135 = AdaptiveEkf.edgeNoiseFactor(1.35);
        check(AdaptiveEkf.edgeNoiseFactor(Double.NaN) == 1.0 && e30 == 1.0 && e90 > e30 && e135 > e90
                        && e135 <= AdaptiveEkf.R_EDGE_MAX_FAC,
                String.format(Locale.US, "Factor 3 (camera edge/corner): 0.30=%.2fx, 0.90=%.2fx, 1.35=%.2fx",
                        e30, e90, e135));

        AdaptiveEkf rEkf = new AdaptiveEkf();
        rEkf.resetPose(40.0, 30.0, 0.0, 0.0);
        for (int k = 1; k <= 5; k++) rEkf.predict(k * 0.02, 40.0, 30.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.State.OK);
        double[] mvStill = synthM3gVec(40.0, 30.0, 0.0);
        rEkf.updateVision(0.10, 2, 2, 0.0, 5.0, 5.0, 1.4, 0.20,
                true, 40.0, 30.0, 0.0, true, TAG_FTC_X_M, TAG_FTC_Y_M, mvStill[0], mvStill[1],
                ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
        double sigStill = rEkf.lastVisionSigmaXyIn();

        rEkf.predict(0.12, 41.2, 30.0, Math.toRadians(3.6), 60.0, 0.0, Math.toRadians(180.0), PoseGuard.State.OK);
        rEkf.predict(0.14, 41.2, 30.0, Math.toRadians(3.6), 0.0, 0.0, 0.0, PoseGuard.State.OK);
        rEkf.predict(0.16, 41.2, 30.0, Math.toRadians(3.6), 0.0, 0.0, 0.0, PoseGuard.State.OK);
        double[] mvPost = synthM3gVec(41.2, 30.0, 3.6);
        rEkf.updateVision(0.16, 2, 2, 0.0, 5.0, 5.0, 3.5, 1.25,
                true, 41.2, 30.0, Math.toRadians(3.6), true, TAG_FTC_X_M, TAG_FTC_Y_M, mvPost[0], mvPost[1],
                ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
        double sigPost = rEkf.lastVisionSigmaXyIn();
        check(rEkf.recentLinSpeedInS() > 40.0 && rEkf.recentOmegaDegS() > 120.0 && sigPost > sigStill * 3.0,
                String.format(Locale.US, "Factor 4 (150 ms recent speed+dist+edge): still=%.2f\" -> post-sprint/corner=%.2f\"",
                        sigStill, sigPost));

        // 5. 1-Tag M3g Heading Freeze under strong cross-covariance P[0][2]/P[1][2]
        System.out.println("\n[5] 1-Tag M3g Heading Freeze & Production Safety");
        AdaptiveEkf ccEkf = new AdaptiveEkf();
        ccEkf.resetPose(30.0, 30.0, Math.toRadians(20.0), 0.0);
        double cx = 30.0, cy = 30.0, ch = Math.toRadians(20.0);
        for (int k = 1; k <= 60; k++) {
            cx += 0.8 * Math.cos(ch);
            cy += 0.8 * Math.sin(ch);
            ccEkf.predict(k * 0.02, cx, cy, ch, 40.0 * Math.cos(ch), 40.0 * Math.sin(ch), 0.0, PoseGuard.State.OK);
        }
        double covXH = ccEkf.covXHeading(), covYH = ccEkf.covYHeading();
        double hBefore = ccEkf.headingRad(), sigHBefore = ccEkf.sigmaHeadingDeg();
        double xBefore = ccEkf.x(), yBefore = ccEkf.y();
        double[] mv1Tag = synthM3gVec(xBefore + 2.5, yBefore - 2.0, Math.toDegrees(hBefore));
        boolean acc1 = ccEkf.updateVision(1.22, 1, 1, 0.0, 5.0, 5.0, 2.0, 0.3,
                false, Double.NaN, Double.NaN, Double.NaN,
                true, TAG_FTC_X_M, TAG_FTC_Y_M, mv1Tag[0], mv1Tag[1],
                ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
        check(acc1 && (Math.abs(covXH) > 1e-3 || Math.abs(covYH) > 1e-3)
                        && Math.hypot(ccEkf.x() - xBefore, ccEkf.y() - yBefore) > 0.1
                        && Math.abs(ccEkf.headingRad() - hBefore) < 1e-12
                        && Math.abs(ccEkf.sigmaHeadingDeg() - sigHBefore) < 1e-12,
                String.format(Locale.US, "1-tag M3g pulls XY while freezing heading & P[2][2] (dH=%.2e, dSigH=%.2e)",
                        Math.abs(ccEkf.headingRad() - hBefore), Math.abs(ccEkf.sigmaHeadingDeg() - sigHBefore)));

        // allowExternalReset = false preserves accumulated EKF offset across large raw Pinpoint jump
        AdaptiveEkf noWipe = new AdaptiveEkf();
        noWipe.resetPose(40.0, 40.0, 0.0, 0.0);
        noWipe.predict(0.02, 40.0, 40.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.State.OK);
        double[] mvNw = synthM3gVec(44.0, 40.0, 0.0);
        for (int k = 1; k <= 5; k++) {
            double tk = 0.02 + k * 0.04;
            noWipe.predict(tk, 40.0, 40.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.State.OK);
            noWipe.updateVision(tk, 2, 2, 0.0, 0.0, 0.0, 1.8, 0.2,
                    true, 44.0, 40.0, 0.0, true, TAG_FTC_X_M, TAG_FTC_Y_M, mvNw[0], mvNw[1],
                    ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
        }
        double xVis = noWipe.x();
        noWipe.predict(0.24, 25.0, 40.0, 0.0, 0.0, 0.0, 0.0, PoseGuard.State.OK);
        check(!noWipe.isAllowExternalReset() && xVis > 42.5 && Math.abs(noWipe.x() - xVis) < 1e-6,
                String.format(Locale.US, "allowExternalReset=false preserves EKF vision offset across 15\" raw jump (x=%.2f\")",
                        noWipe.x()));

        // Adversarial NaN/Inf stress (10,000 steps)
        AdaptiveEkf stress = new AdaptiveEkf();
        stress.resetPose(50.0, 50.0, 0.5, 0.0);
        int nanCount = 0;
        for (int i = 1; i <= 10_000; i++) {
            double ts = i * 0.02;
            if (i % 97 == 0) {
                stress.predict(ts, Double.NaN, 50.0, 0.5, Double.POSITIVE_INFINITY, Double.NaN, 0.0, PoseGuard.State.OK);
                stress.updateVision(ts, 2, 2, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                        true, Double.NaN, 50.0, Double.POSITIVE_INFINITY, false, 0, 0, 0, 0,
                        ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
            } else {
                double sx = 50.0 + 10.0 * Math.sin(ts * 0.5);
                double sy = 50.0 + 10.0 * Math.cos(ts * 0.5);
                stress.predict(ts, sx, sy, 0.5 + 0.1 * Math.sin(ts), 5.0 * Math.cos(ts * 0.5), -5.0 * Math.sin(ts * 0.5),
                        0.1 * Math.cos(ts), PoseGuard.State.OK);
                if (i % 10 == 0) {
                    double[] mvs = synthM3gVec(sx, sy, Math.toDegrees(0.5 + 0.1 * Math.sin(ts)));
                    stress.updateVision(ts, 2, 2, 5.0, 10.0, 5.0, 2.0, 0.4,
                            true, sx, sy, 0.5 + 0.1 * Math.sin(ts), true, TAG_FTC_X_M, TAG_FTC_Y_M, mvs[0], mvs[1],
                            ROT_DEG, CENTER, WALL_MIN, WALL_MAX);
                }
            }
            if (!stress.isCovarianceFinite()) nanCount++;
        }
        check(nanCount == 0 && stress.isCovarianceFinite(),
                String.format(Locale.US, "10,000-step adversarial NaN/Inf stress: nanCount=%d", nanCount));

        System.out.printf(Locale.US, "%n=== SUMMARY: %d PASSED, %d FAILED ===%n", passed, failed);
        if (failed > 0) System.exit(1);
    }
}
