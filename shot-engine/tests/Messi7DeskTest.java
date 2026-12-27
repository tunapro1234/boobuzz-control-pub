package org.firstinspires.ftc.teamcode.aim;

import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.Locale;

/**
 * Pure-Java 8 verification suite for Messi7TableGen, ShotTableM7, ShotEngine, and Messi7Engine.
 * Zero FTC SDK or Gradle dependencies.
 */
public final class Messi7DeskTest {
    private static int passed = 0;
    private static int failed = 0;

    private static void check(boolean cond, String msg) {
        if (cond) {
            passed++;
            System.out.println("  [PASS] " + msg);
        } else {
            failed++;
            System.out.println("  [FAIL] " + msg);
        }
    }

    public static void main(String[] args) throws Exception {
        if (args.length < 2) {
            throw new IllegalArgumentException("Usage: Messi7DeskTest <reference_messi7.bin> <regenerated_messi7.bin>");
        }
        File refFile = new File(args[0]).getCanonicalFile();
        File genFile = new File(args[1]).getCanonicalFile();

        System.out.println("=== Messi7 Shot Engine Verification Suite ===");

        // 1. Binary format, size, header & byte-for-byte reproducibility
        System.out.println("\n[1] M7ST v1 Binary Format & Byte-for-Byte Reproducibility");
        check(refFile.isFile(), "reference messi7_shot_table.bin exists (" + refFile.getName() + ")");
        check(genFile.isFile(), "regenerated messi7_shot_table.bin exists");
        check(refFile.length() == 524656L, "file size == 524656 bytes (actual=" + refFile.length() + ")");

        int magic, ver;
        try (DataInputStream dis = new DataInputStream(new FileInputStream(refFile))) {
            magic = dis.readInt();
            ver = dis.readInt();
        }
        check(magic == ShotTableM7.MAGIC && ver == ShotTableM7.VERSION,
                String.format(Locale.US, "M7ST v1 header valid (magic=0x%08X, ver=%d)", magic, ver));

        byte[] refBytes = Files.readAllBytes(refFile.toPath());
        byte[] genBytes = Files.readAllBytes(genFile.toPath());
        check(Arrays.equals(refBytes, genBytes),
                "regenerated FIT_A messi7_shot_table.bin matches shipped binary byte-for-byte");

        // 2. Messi7Engine loading (file, resource, stream) & unloaded safety
        System.out.println("\n[2] Messi7Engine Loaders, Stationary Range & Bias Support");
        Messi7Engine engine = Messi7Engine.loadFromFile(refFile);
        Messi7Engine fromRes = Messi7Engine.loadFromResource("/messi7_shot_table.bin");
        check(engine.isLoaded() && fromRes.isLoaded() && "Messi7".equals(engine.name()) && engine.hoodColumnCount() == 18,
                "Messi7Engine loads from File and classpath resource (nh=" + engine.hoodColumnCount() + ")");

        ShotEngine.Solution sol = new ShotEngine.Solution();
        Messi7Engine unloaded = new Messi7Engine(null);
        check(!unloaded.solveStationaryInto(50.0, Double.NaN, sol) && !sol.valid && "NO_TABLE".equals(sol.blockReason),
                "unloaded Messi7Engine fails cleanly with NO_TABLE");

        int minStatD = (int) Math.round(engine.minDistIn());
        int maxStatD = (int) Math.round(engine.maxDistIn());
        int expectedStat = maxStatD - minStatD + 1;
        int statOk = 0;
        double prevHood = -1.0;
        boolean monoHood = true;
        for (int d = minStatD; d <= maxStatD; d++) {
            if (engine.solveStationaryInto(d, Double.NaN, sol)
                    && sol.valid && Double.isFinite(sol.hood) && Double.isFinite(sol.rpm)
                    && sol.rpm >= sol.rpmMin && sol.rpm <= sol.rpmMax
                    && Double.isFinite(sol.horizSpeedInS) && sol.horizSpeedInS > 0.0) {
                statOk++;
                if (prevHood >= 0.0 && sol.hood < prevHood - 1e-6) monoHood = false;
                prevHood = sol.hood;
            }
        }
        check(minStatD == 23 && maxStatD == 110 && statOk == expectedStat,
                "stationary valid across all " + expectedStat + " integer distances "
                        + minStatD + ".." + maxStatD + "\" (" + statOk + "/" + expectedStat + ")");
        check(monoHood, "hoodOpt(d) is strictly monotonic non-decreasing across " + minStatD + ".." + maxStatD + "\"");

        // Aim bias shifts RPM within [rpmMin, rpmMax]
        ShotEngine.Solution sMid = new ShotEngine.Solution();
        ShotEngine.Solution sHigh = new ShotEngine.Solution();
        engine.applyBiases(0.0, 0.0);
        engine.solveStationaryInto(60.0, Double.NaN, sMid);
        engine.applyBiases(0.5, 0.0);
        engine.solveStationaryInto(60.0, Double.NaN, sHigh);
        engine.applyBiases(0.0, 0.0);
        check(sHigh.valid && sHigh.rpm > sMid.rpm && sHigh.rpm <= sHigh.rpmMax,
                String.format(Locale.US, "aimBias +0.5 shifts RPM upward inside window (%.1f -> %.1f RPM)", sMid.rpm, sHigh.rpm));

        // 3. 3D Shoot-on-the-Move (SOTM), OOB & Hot-Path Latency
        System.out.println("\n[3] 3D SOTM Strafe Antisymmetry, Radial Shift, OOB & Latency");
        ShotEngine.Solution sLeft = new ShotEngine.Solution();
        ShotEngine.Solution sRight = new ShotEngine.Solution();
        boolean okL = engine.solveInto(60.0, 0.0, +45.0, Double.NaN, sLeft);
        boolean okR = engine.solveInto(60.0, 0.0, -45.0, Double.NaN, sRight);
        check(okL && okR && sLeft.leadYawDeg < -5.0 && sRight.leadYawDeg > 5.0
                        && Math.abs(sLeft.leadYawDeg + sRight.leadYawDeg) < 1e-6
                        && Double.isFinite(sLeft.vRadEffInS) && sLeft.vRadEffInS < 0.0
                        && Double.isFinite(sLeft.horizSpeedInS) && sLeft.horizSpeedInS > 50.0,
                String.format(Locale.US, "SOTM strafe antisymmetry: +45->%.2f deg, -45->%.2f deg (vRadEff=%.1f)",
                        sLeft.leadYawDeg, sRight.leadYawDeg, sLeft.vRadEffInS));

        ShotEngine.Solution sToward = new ShotEngine.Solution();
        boolean okTw = engine.solveInto(60.0, +40.0, 0.0, Double.NaN, sToward);
        check(okTw && sToward.rpm < sMid.rpm - 20.0,
                String.format(Locale.US, "SOTM radial +40 in/s lowers RPM (%.1f -> %.1f)", sMid.rpm, sToward.rpm));

        boolean oobOk = !engine.solveStationaryInto(5.0, Double.NaN, sol)
                && !sol.valid && "OOB_DIST".equals(sol.blockReason);
        check(oobOk, "OOB distance rejected cleanly (blockReason=" + sol.blockReason + ")");

        for (int i = 0; i < 10_000; i++) {
            engine.solveInto(25.0 + (i % 80), -20.0 + (i % 50), -30.0 + (i % 60), Double.NaN, sol);
        }
        int iters = 50_000;
        long t0 = System.nanoTime();
        for (int i = 0; i < iters; i++) {
            engine.solveInto(25.0 + (i % 80), -20.0 + (i % 50), -30.0 + (i % 60), Double.NaN, sol);
        }
        double sotmMs = (System.nanoTime() - t0) / 1e6 / iters;
        check(sotmMs < 0.05, String.format(Locale.US, "hot-path SOTM latency %.5f ms (< 0.05 ms)", sotmMs));

        // 4. Quantitative 3-error Monte Carlo vs M7 baseline
        System.out.println("\n[4] 3-Error Monte Carlo Robustness (Messi7 vs legacy M7 baseline)");
        Messi7TableGen.Params p = new Messi7TableGen.Params();
        Messi7TableGen.TableData messiTbl = Messi7TableGen.readBinary(refFile);
        Messi7TableGen.TableData m7Base = Messi7TableGen.buildM7BaselineOnGrid(p, messiTbl);

        Messi7TableGen.McSummary m7Match = Messi7TableGen.evaluateTableMonteCarlo(m7Base, 25.0, 1.5, 2.0, 200, 2557717);
        Messi7TableGen.McSummary meMatch = Messi7TableGen.evaluateTableMonteCarlo(messiTbl, 25.0, 1.5, 2.0, 200, 2557717);
        Messi7TableGen.McSummary m7Harsh = Messi7TableGen.evaluateTableMonteCarlo(m7Base, 40.0, 2.5, 3.0, 200, 2557717);
        Messi7TableGen.McSummary meHarsh = Messi7TableGen.evaluateTableMonteCarlo(messiTbl, 40.0, 2.5, 3.0, 200, 2557717);

        check(meMatch.allAvgPct > m7Match.allAvgPct && meMatch.midAvgPct > m7Match.midAvgPct
                        && meMatch.nanOrInfCount <= m7Match.nanOrInfCount && meMatch.nanOrInfCount <= 2,
                String.format(Locale.US, "Match MC (+-25RPM/+-1.5d/+-2in): Messi7 %.2f%% (mid %.2f%%, oob=%d) > M7 %.2f%% (mid %.2f%%, oob=%d)",
                        meMatch.allAvgPct, meMatch.midAvgPct, meMatch.nanOrInfCount,
                        m7Match.allAvgPct, m7Match.midAvgPct, m7Match.nanOrInfCount));
        check(meHarsh.allAvgPct > m7Harsh.allAvgPct && meHarsh.midAvgPct > m7Harsh.midAvgPct
                        && meHarsh.nanOrInfCount <= m7Harsh.nanOrInfCount && meHarsh.nanOrInfCount <= 2,
                String.format(Locale.US, "Harsh MC (+-40RPM/+-2.5d/+-3in): Messi7 %.2f%% (mid %.2f%%, oob=%d) > M7 %.2f%% (mid %.2f%%, oob=%d)",
                        meHarsh.allAvgPct, meHarsh.midAvgPct, meHarsh.nanOrInfCount,
                        m7Harsh.allAvgPct, m7Harsh.midAvgPct, m7Harsh.nanOrInfCount));

        System.out.printf(Locale.US, "%n=== SUMMARY: %d PASSED, %d FAILED ===%n", passed, failed);
        if (failed > 0) System.exit(1);
    }
}
