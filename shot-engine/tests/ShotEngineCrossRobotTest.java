package org.firstinspires.ftc.teamcode.aim;

import java.io.File;
import java.io.FileInputStream;
import java.util.Locale;

/**
 * Self-contained pure-Java-8 verification suite for ShotTableM7, ShotTableGen outputs,
 * and BucketShotSolver across both ZAĞANOS (adjustable hood) and a non-ZAĞANOS fixed-hood
 * direct-drive robot table.
 */
public final class ShotEngineCrossRobotTest {
    private static int passed = 0;
    private static int failed = 0;

    private static void check(String name, boolean ok, String detail) {
        if (ok) {
            passed++;
            System.out.printf(Locale.US, "- [PASS] %s (%s)%n", name, detail);
        } else {
            failed++;
            System.out.printf(Locale.US, "- [FAIL] %s (%s)%n", name, detail);
        }
    }

    public static void main(String[] args) throws Exception {
        if (args.length < 2) {
            throw new IllegalArgumentException(
                    "Usage: ShotEngineCrossRobotTest <zaganos.bin> <other_fixed_hood.bin>");
        }
        File zagFile = new File(args[0]);
        File otherFile = new File(args[1]);

        System.out.println("# Pure-Java 8 Shot Engine Cross-Robot Verification");
        System.out.println();

        // 1. ZAĞANOS adjustable-hood table: loadFromFile + load(InputStream)
        ShotTableM7 zagFromFile = ShotTableM7.loadFromFile(zagFile);
        ShotTableM7 zagFromStream = ShotTableM7.load(new FileInputStream(zagFile));

        check("Zaganos_GridDimensions",
                zagFromFile.nd() == 91 && zagFromFile.nv() == 20 && zagFromFile.nh() == 18,
                String.format(Locale.US, "%dx%dx%d", zagFromFile.nd(), zagFromFile.nv(), zagFromFile.nh()));

        ShotTableM7.Result rFile = new ShotTableM7.Result();
        ShotTableM7.Result rStream = new ShotTableM7.Result();
        boolean okFile = zagFromFile.solveStationary(55.0, 0.0, 0.0, rFile);
        boolean okStream = zagFromStream.solveStationary(55.0, 0.0, 0.0, rStream);
        check("Zaganos_LoadFromFile_vs_InputStream_ExactMatch",
                okFile && okStream
                        && Double.compare(rFile.rpm, rStream.rpm) == 0
                        && Double.compare(rFile.hood, rStream.hood) == 0
                        && Double.compare(rFile.tofSec, rStream.tofSec) == 0,
                String.format(Locale.US, "d=55in rpm=%.1f hood=%.3f tof=%.3fs", rFile.rpm, rFile.hood, rFile.tofSec));

        // Stationary monotonicity & valid envelope across range
        ShotTableM7.Result zClose = zagFromFile.solveStationary(30.0, 0.0, 0.0);
        ShotTableM7.Result zMid = zagFromFile.solveStationary(60.0, 0.0, 0.0);
        ShotTableM7.Result zFar = zagFromFile.solveStationary(95.0, 0.0, 0.0);
        check("Zaganos_StationaryEnvelope_MonotonicHood",
                zClose.valid && zMid.valid && zFar.valid
                        && zClose.hood <= zMid.hood + 1e-6 && zMid.hood <= zFar.hood + 1e-6
                        && zClose.rpm >= 600.0 && zFar.rpm <= 3000.0,
                String.format(Locale.US, "hood: %.3f -> %.3f -> %.3f | rpm: %.0f -> %.0f -> %.0f",
                        zClose.hood, zMid.hood, zFar.hood, zClose.rpm, zMid.rpm, zFar.rpm));

        // 3D SOTM moving solve (approaching + strafing)
        ShotTableM7.Result zMov = new ShotTableM7.Result();
        boolean okZMov = zagFromFile.solveMoving(65.0, 40.0, 40.0, 0.0, 0.0, zMov);
        check("Zaganos_SolveMoving_3D_SOTM",
                okZMov && zMov.valid && zMov.leadYawDeg < -5.0 && zMov.leadYawDeg > -45.0
                        && Double.isFinite(zMov.rpm) && Double.isFinite(zMov.tofSec),
                String.format(Locale.US, "d=65 vR=+40 vT=+40 -> rpm=%.1f hood=%.3f lead=%.2f deg",
                        zMov.rpm, zMov.hood, zMov.leadYawDeg));

        // Out-of-bounds distance cleanly rejected
        ShotTableM7.Result zOob = new ShotTableM7.Result();
        boolean okZOob = zagFromFile.solveMoving(5.0, 0.0, 0.0, 0.0, 0.0, zOob);
        check("Zaganos_OOB_DistRejected",
                !okZOob && !zOob.valid && "OOB_DIST".equals(zOob.blockReason),
                "reason=" + zOob.blockReason);

        // 2. Non-ZAĞANOS fixed-hood direct-drive robot table
        ShotTableM7 otherFileTbl = ShotTableM7.loadFromFile(otherFile.getAbsolutePath());
        ShotTableM7 otherStreamTbl = ShotTableM7.load(new FileInputStream(otherFile));

        check("OtherRobot_FixedHood_GridAndPhysics",
                otherFileTbl.nh() == 1
                        && Math.abs(otherFileTbl.hMin() - 62.0) < 1e-6
                        && Math.abs(otherFileTbl.thetaDeg(62.0) - 62.0) < 1e-6
                        && otherFileTbl.nd() == 8
                        && Math.abs(otherFileTbl.dMin() - 40.0) < 1e-6
                        && Math.abs(otherFileTbl.dMax() - 130.0) < 1e-6,
                String.format(Locale.US, "%dx%dx%d theta(62)=%.1f deg kv=%.4f cd=%.5f",
                        otherFileTbl.nd(), otherFileTbl.nv(), otherFileTbl.nh(),
                        otherFileTbl.thetaDeg(62.0), otherFileTbl.kv(62.0), otherFileTbl.cd()));

        // Find at least one valid stationary distance and verify File vs Stream match + solveMoving
        double validD = Double.NaN;
        ShotTableM7.Result oStatF = new ShotTableM7.Result();
        ShotTableM7.Result oStatS = new ShotTableM7.Result();
        int validStatCount = 0;
        for (double d = otherFileTbl.dMin(); d <= otherFileTbl.dMax() + 1e-6; d += 5.0) {
            if (otherFileTbl.solveStationary(d, 0.0, 0.0, oStatF)) {
                validStatCount++;
                if (Double.isNaN(validD)) {
                    validD = d;
                }
            }
        }
        boolean oStatOk = Double.isFinite(validD)
                && otherFileTbl.solveStationary(validD, 0.0, 0.0, oStatF)
                && otherStreamTbl.solveStationary(validD, 0.0, 0.0, oStatS);
        check("OtherRobot_FixedHood_StationarySolve",
                oStatOk && validStatCount >= 3
                        && Math.abs(oStatF.hood - 62.0) < 1e-6
                        && oStatF.rpm >= 2500.0 && oStatF.rpm <= 4500.0
                        && Double.compare(oStatF.rpm, oStatS.rpm) == 0,
                String.format(Locale.US, "validD=%.1fin (%d pts) rpm=%.1f hood=%.1f tof=%.3fs",
                        validD, validStatCount, oStatF.rpm, oStatF.hood, oStatF.tofSec));

        // Moving solve on fixed-hood robot (use middle of valid stationary span)
        double midD = 0.5 * (otherFileTbl.minStationaryDistIn() + otherFileTbl.maxStationaryDistIn());
        ShotTableM7.Result oMov = new ShotTableM7.Result();
        boolean oMovOk = otherFileTbl.solveMoving(midD, 25.0, -30.0, 0.0, 0.0, oMov);
        check("OtherRobot_FixedHood_SolveMoving",
                oMovOk && oMov.valid
                        && Math.abs(oMov.hood - 62.0) < 1e-6
                        && oMov.leadYawDeg > 2.0 && oMov.leadYawDeg < 45.0
                        && oMov.rpm >= 2500.0 && oMov.rpm <= 4500.0,
                String.format(Locale.US, "d=%.1fin vR=+25 vT=-30 -> rpm=%.1f hood=%.1f lead=+%.2f deg",
                        midD, oMov.rpm, oMov.hood, oMov.leadYawDeg));

        // 3. BucketShotSolver standalone pure-Java verification (default + custom aero)
        BucketShotSolver.Result bStat = new BucketShotSolver.Result();
        boolean bStatOk = BucketShotSolver.solveInto(
                10.24, 10.24, BucketShotSolver.DEFAULT_CD, BucketShotSolver.DEFAULT_LAUNCH_Z_IN,
                50.0, 0.0, 0.0, 0.0, 0.0, false, bStat);
        check("BucketShotSolver_FloorBucket_Stationary",
                bStatOk && bStat.valid && bStat.entryDeg <= -35.0
                        && bStat.rpm >= BucketShotSolver.MIN_RPM && bStat.rpm <= BucketShotSolver.MAX_RPM,
                String.format(Locale.US, "d=50in rpm=%.1f hood=%.3f entry=%.1f deg buildMs=%d",
                        bStat.rpm, bStat.hood, bStat.entryDeg, BucketShotSolver.lastBuildMs()));

        BucketShotSolver.Result bMov = new BucketShotSolver.Result();
        boolean bMovOk = BucketShotSolver.solveMoving(55.0, 20.0, 25.0, 0.0, 0.0, true, bMov);
        check("BucketShotSolver_FloorBucket_Moving",
                bMovOk && bMov.valid && bMov.leadYawDeg < -2.0 && bMov.entryDeg <= -35.0,
                String.format(Locale.US, "d=55in vR=+20 vT=+25 -> rpm=%.1f hood=%.3f lead=%.2f deg",
                        bMov.rpm, bMov.hood, bMov.leadYawDeg));

        // Custom robot aero parameters through BucketShotSolver
        BucketShotSolver.Result bCustom = new BucketShotSolver.Result();
        boolean bCustomOk = BucketShotSolver.solveInto(
                18.0, 16.0, 0.018, 12.0,
                0.180, 0.0, 10.0, 76.0, -25.0,
                60.0, -15.0, 20.0, 0.0, 0.0, true, bCustom);
        check("BucketShotSolver_CustomAero_Moving",
                bCustomOk && bCustom.valid && bCustom.leadYawDeg < -1.0 && bCustom.entryDeg <= -35.0,
                String.format(Locale.US, "d=60in custom aero -> rpm=%.1f hood=%.3f lead=%.2f deg",
                        bCustom.rpm, bCustom.hood, bCustom.leadYawDeg));

        System.out.println();
        System.out.printf(Locale.US, "Summary: %d/%d shot-engine assertions PASSED%n", passed, passed + failed);
        if (failed > 0) {
            System.exit(1);
        }
    }
}
