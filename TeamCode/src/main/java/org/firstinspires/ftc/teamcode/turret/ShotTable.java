package org.firstinspires.ftc.teamcode.turret;

import java.util.Arrays;

/**
 * Flywheel velocity (encoder ticks per second) for a horizontal distance from the turret pivot to
 * the CELL opening (inches). Linear interpolation between points, clamped at both ends.
 *
 * PLACEHOLDER POINTS. Run the "Shot Tuning" OpMode, record a velocity that scores from 4-6
 * distances across your shooting range, and replace these.
 */
public final class ShotTable {
    private ShotTable() { }

    public static double[][] POINTS = {
            {36, 1300},
            {60, 1500},
            {84, 1700},
            {108, 1900},
            {132, 2100},
    };

    public static double velocityFor(double distance) { return interpolate(POINTS, distance); }

    public static double interpolate(double[][] points, double distance) {
        if (points == null || points.length == 0 || !Double.isFinite(distance)) return Double.NaN;
        double[][] sorted = points.clone();
        Arrays.sort(sorted, (a, b) -> Double.compare(a[0], b[0]));
        if (distance <= sorted[0][0]) return sorted[0][1];
        for (int i = 1; i < sorted.length; i++) {
            if (distance <= sorted[i][0]) {
                double[] a = sorted[i - 1], b = sorted[i];
                if (b[0] == a[0]) return b[1];
                return a[1] + (distance - a[0]) / (b[0] - a[0]) * (b[1] - a[1]);
            }
        }
        return sorted[sorted.length - 1][1];
    }
}
