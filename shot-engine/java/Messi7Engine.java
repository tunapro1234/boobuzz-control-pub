package org.firstinspires.ftc.teamcode.aim;

import java.io.File;
import java.io.IOException;
import java.io.InputStream;

/**
 * Standalone, zero-dependency 3-error Robust ballistic Shot Engine ("Messi7") backed by
 * {@link ShotTableM7}.
 *
 * <p>Provides O(1) zero-allocation stationary and 3D Shoot-on-the-Move (SOTM) solves
 * ({@code < 0.05 ms}) on a single-threaded FTC control loop.
 *
 * <p>Quick drop-in usage:
 * <pre>{@code
 * Messi7Engine engine = Messi7Engine.loadFromResource("/messi7_shot_table.bin");
 * ShotEngine.Solution sol = new ShotEngine.Solution(); // allocate once
 * if (engine.solveInto(distIn, vRadInS, vTanInS, Double.NaN, sol)) {
 *     shooter.setTargetRpm(sol.rpm);
 *     hood.setPosition(sol.hood);
 *     turret.update(goalYawDeg + sol.leadYawDeg, omegaFfDegS, shooter.rpm());
 * }
 * }</pre>
 */
public final class Messi7Engine implements ShotEngine {

    public static final String DEFAULT_RESOURCE_PATH = ShotTableM7.DEFAULT_RESOURCE_PATH;
    private static final double STATIONARY_VEL_EPS = 1e-6;

    private final ShotTableM7 table;
    private double aimBias = 0.0;
    private double hoodBias = 0.0;

    // Preallocated scratch struct for zero-allocation hot path
    private final ShotTableM7.Result scratch = new ShotTableM7.Result();

    public Messi7Engine(ShotTableM7 table) {
        this.table = table;
    }

    public static Messi7Engine loadFromResource() throws IOException {
        return new Messi7Engine(ShotTableM7.loadFromResource(DEFAULT_RESOURCE_PATH));
    }

    public static Messi7Engine loadFromResource(String resourcePath) throws IOException {
        return new Messi7Engine(ShotTableM7.loadFromResource(resourcePath));
    }

    public static Messi7Engine loadFromFile(File file) throws IOException {
        return new Messi7Engine(ShotTableM7.loadFromFile(file));
    }

    public static Messi7Engine loadFromFile(String path) throws IOException {
        return new Messi7Engine(ShotTableM7.loadFromFile(path));
    }

    public static Messi7Engine load(InputStream in) throws IOException {
        return new Messi7Engine(ShotTableM7.load(in));
    }

    public ShotTableM7 table() {
        return table;
    }

    @Override
    public String name() {
        return "Messi7";
    }

    public boolean isLoaded() {
        return table != null;
    }

    @Override
    public double minDistIn() {
        return table != null ? table.minStationaryDistIn() : Double.NaN;
    }

    @Override
    public double maxDistIn() {
        return table != null ? table.maxStationaryDistIn() : Double.NaN;
    }

    public int hoodColumnCount() {
        return table != null ? table.nh() : 0;
    }

    public Messi7Engine setAimBias(double aimBias) {
        this.aimBias = Double.isFinite(aimBias) ? Math.max(-0.85, Math.min(0.85, aimBias)) : 0.0;
        return this;
    }

    public Messi7Engine setHoodBias(double hoodBias) {
        this.hoodBias = Double.isFinite(hoodBias) ? Math.max(-1.0, Math.min(1.0, hoodBias)) : 0.0;
        return this;
    }

    @Override
    public void applyBiases(double aimBias, double hoodBias) {
        setAimBias(aimBias);
        setHoodBias(hoodBias);
    }

    @Override
    public boolean solveInto(double distIn, double vRadInS, double vTanInS, double actualRpm, Solution out) {
        if (out == null) {
            throw new IllegalArgumentException("out must not be null");
        }
        if (table == null) {
            out.fail("NO_TABLE");
            return false;
        }

        boolean moving = Math.abs(vRadInS) > STATIONARY_VEL_EPS || Math.abs(vTanInS) > STATIONARY_VEL_EPS;
        boolean ok = moving
                ? table.solveMoving(distIn, vRadInS, vTanInS, aimBias, hoodBias, scratch)
                : table.solveStationary(distIn, aimBias, hoodBias, scratch);

        if (!ok || !scratch.valid) {
            out.fail(scratch.blockReason != null ? scratch.blockReason : "NO_VALID_CELL");
            return false;
        }

        out.valid = scratch.valid;
        out.hood = scratch.hood;
        out.rpm = scratch.rpm;
        out.rpmMin = scratch.rpmMin;
        out.rpmMax = scratch.rpmMax;
        out.rpmTol = scratch.rpmTol;
        out.tofSec = scratch.tofSec;
        out.entryDeg = scratch.entryDeg;
        out.leadYawDeg = scratch.leadYawDeg;
        out.vRadEffInS = scratch.vRadEffInS;
        out.horizSpeedInS = scratch.horizSpeedInS;
        out.blockReason = scratch.blockReason;
        return true;
    }
}
