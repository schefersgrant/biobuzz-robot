package org.firstinspires.ftc.teamcode.sub_systems;

import java.util.Arrays;

/**
 * Distance -> launcher speed lookup.
 *
 * Fill it with the Shot Table Tuner: at each distance, find the flywheel speed that scores and
 * record it. The tuner prints the two lines to paste below.
 *
 * Between recorded distances the speed is interpolated in a straight line; outside the table it
 * uses the nearest end (it never guesses beyond what you measured). With an empty table it uses
 * Launcher.SHOT_SPEED.
 *
 * Distances are inches from the robot's centre to the aim point (the same number TeleOp shows
 * as "Distance to goal"). Speeds are launcher encoder ticks per second, so the table only works
 * once the launcher's speed control is tuned (Launcher.kV > 0).
 */
public final class ShotTable {
    private ShotTable() {}

    // ---- Paste the Shot Table Tuner's output here (distances must be increasing) ----
    public static double[] DISTANCES_IN = {};
    public static double[] SPEEDS = {};

    /** Launcher speed (ticks/s) for a shot from {@code distanceIn}. */
    public static double speedFor(double distanceIn) {
        int n = Math.min(DISTANCES_IN.length, SPEEDS.length);
        if (n == 0) return Launcher.SHOT_SPEED;
        if (distanceIn <= DISTANCES_IN[0]) return SPEEDS[0];
        if (distanceIn >= DISTANCES_IN[n - 1]) return SPEEDS[n - 1];
        for (int i = 1; i < n; i++) {
            if (distanceIn <= DISTANCES_IN[i]) {
                double d0 = DISTANCES_IN[i - 1], d1 = DISTANCES_IN[i];
                double t = (distanceIn - d0) / (d1 - d0);
                return SPEEDS[i - 1] + t * (SPEEDS[i] - SPEEDS[i - 1]);
            }
        }
        return SPEEDS[n - 1];
    }

    public static boolean isEmpty() {
        return Math.min(DISTANCES_IN.length, SPEEDS.length) == 0;
    }

    public static int size() {
        return Math.min(DISTANCES_IN.length, SPEEDS.length);
    }

    /** True if {@code distanceIn} is outside the measured range (the speed is just clamped). */
    public static boolean outOfRange(double distanceIn) {
        int n = size();
        return n > 0 && (distanceIn < DISTANCES_IN[0] || distanceIn > DISTANCES_IN[n - 1]);
    }

    /**
     * Adds or replaces a point (a point within {@code mergeIn} inches of an existing one replaces
     * it) and keeps the table sorted. Used by the tuner; changes last until the app restarts.
     */
    public static void put(double distanceIn, double speed, double mergeIn) {
        int n = size();
        double[] d = Arrays.copyOf(DISTANCES_IN, n);
        double[] s = Arrays.copyOf(SPEEDS, n);
        for (int i = 0; i < n; i++) {
            if (Math.abs(d[i] - distanceIn) <= mergeIn) {
                d[i] = distanceIn;
                s[i] = speed;
                set(d, s);
                return;
            }
        }
        d = Arrays.copyOf(d, n + 1);
        s = Arrays.copyOf(s, n + 1);
        d[n] = distanceIn;
        s[n] = speed;
        set(d, s);
    }

    /** Removes the point nearest to {@code distanceIn}. */
    public static void removeNearest(double distanceIn) {
        int n = size();
        if (n == 0) return;
        int best = 0;
        for (int i = 1; i < n; i++) {
            if (Math.abs(DISTANCES_IN[i] - distanceIn) < Math.abs(DISTANCES_IN[best] - distanceIn)) best = i;
        }
        double[] d = new double[n - 1], s = new double[n - 1];
        for (int i = 0, j = 0; i < n; i++) {
            if (i == best) continue;
            d[j] = DISTANCES_IN[i];
            s[j++] = SPEEDS[i];
        }
        DISTANCES_IN = d;
        SPEEDS = s;
    }

    /** The two lines to paste into this file. */
    public static String asCode() {
        StringBuilder d = new StringBuilder("DISTANCES_IN = {"), s = new StringBuilder("SPEEDS = {");
        for (int i = 0; i < size(); i++) {
            if (i > 0) { d.append(", "); s.append(", "); }
            d.append(String.format("%.1f", DISTANCES_IN[i]));
            s.append(String.format("%.0f", SPEEDS[i]));
        }
        return d.append("};\n").append(s.append("};")).toString();
    }

    /** Sorts both arrays by distance. */
    private static void set(double[] d, double[] s) {
        Integer[] idx = new Integer[d.length];
        for (int i = 0; i < idx.length; i++) idx[i] = i;
        Arrays.sort(idx, (a, b) -> Double.compare(d[a], d[b]));
        double[] ds = new double[d.length], ss = new double[s.length];
        for (int i = 0; i < idx.length; i++) {
            ds[i] = d[idx[i]];
            ss[i] = s[idx[i]];
        }
        DISTANCES_IN = ds;
        SPEEDS = ss;
    }
}
