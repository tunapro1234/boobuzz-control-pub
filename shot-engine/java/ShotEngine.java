package org.firstinspires.ftc.teamcode.aim;

/**
 * Pure Java 8, zero-allocation ballistic Shot Engine interface.
 *
 * <p>Callers allocate a single reusable {@link Solution} once (e.g. as a field on their OpMode or
 * Robot class) and pass it to {@link #solveInto(double, double, double, double, Solution)} on
 * every control loop tick with zero heap allocations.
 */
public interface ShotEngine {

    /** Human-readable engine name (e.g. {@code "Messi7"}). */
    String name();

    /**
     * Computes a shot solution into {@code out} without heap allocations.
     *
     * @param distIn    horizontal distance from turret pivot to target center (inches)
     * @param vRadInS   robot velocity component along turret-to-target ray (in/s, + = toward goal)
     * @param vTanInS   robot velocity component perpendicular to ray (in/s, + = left of ray)
     * @param actualRpm live flywheel velocity (RPM), or {@link Double#NaN} if unknown / ignored
     * @param out       reusable output struct populated in-place
     * @return {@code true} if a valid solution was written to {@code out}, {@code false} otherwise
     */
    boolean solveInto(double distIn, double vRadInS, double vTanInS, double actualRpm, Solution out);

    /** Convenience stationary solve ({@code vRad = 0, vTan = 0}) into reusable {@code out}. */
    default boolean solveStationaryInto(double distIn, double actualRpm, Solution out) {
        return solveInto(distIn, 0.0, 0.0, actualRpm, out);
    }

    /** Minimum valid stationary distance (inches), or {@link Double#NaN} if unbounded. */
    default double minDistIn() {
        return Double.NaN;
    }

    /** Maximum valid stationary distance (inches), or {@link Double#NaN} if unbounded. */
    default double maxDistIn() {
        return Double.NaN;
    }

    /** Applies runtime aim and hood biases (no-op for engines that do not support bias tuning). */
    default void applyBiases(double aimBias, double hoodBias) {
    }

    /** Reusable zero-allocation shot solution struct. */
    final class Solution {
        public boolean valid;
        public double hood;
        public double rpm;
        public double rpmMin;
        public double rpmMax;
        public double rpmTol;
        public double tofSec;
        public double entryDeg;
        public double leadYawDeg;
        public double vRadEffInS;
        public double horizSpeedInS;
        public String blockReason;

        public void reset() {
            valid = false;
            hood = Double.NaN;
            rpm = Double.NaN;
            rpmMin = Double.NaN;
            rpmMax = Double.NaN;
            rpmTol = Double.NaN;
            tofSec = Double.NaN;
            entryDeg = Double.NaN;
            leadYawDeg = 0.0;
            vRadEffInS = Double.NaN;
            horizSpeedInS = Double.NaN;
            blockReason = null;
        }

        public void fail(String reason) {
            reset();
            blockReason = reason;
        }
    }
}
