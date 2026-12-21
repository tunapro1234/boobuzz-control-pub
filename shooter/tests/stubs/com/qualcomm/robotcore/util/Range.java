package com.qualcomm.robotcore.util;

/** Minimal standalone test stub for FTC SDK Range (no external jars required). */
public final class Range {
    private Range() { }

    public static double clip(double number, double min, double max) {
        if (number < min) return min;
        if (number > max) return max;
        return number;
    }

    public static int clip(int number, int min, int max) {
        if (number < min) return min;
        if (number > max) return max;
        return number;
    }
}
