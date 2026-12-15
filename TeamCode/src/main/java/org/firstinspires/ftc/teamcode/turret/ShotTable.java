package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

import java.util.Arrays;

/**
 * Flywheel velocity (encoder ticks per second) for a horizontal distance from the turret pivot to
 * the CELL opening (inches). Linear interpolation between points, clamped at both ends.
 * The points are ShooterConfig.SHOT_TABLE, read on every call. When USE_LINEAR_REGRESSION is
 * enabled, uses the calibrated line instead, clamped to its measured distance range.
 */
public final class ShotTable {
    private ShotTable() { }

    public static double velocityFor(double distance) {
        if (ShooterConfig.USE_LINEAR_REGRESSION) {
            return ShotRegression.predict(ShooterConfig.REGRESSION_SLOPE, ShooterConfig.REGRESSION_INTERCEPT,
                    ShooterConfig.REGRESSION_MIN_DISTANCE, ShooterConfig.REGRESSION_MAX_DISTANCE, distance);
        }
        return interpolate(ShooterConfig.SHOT_TABLE, distance);
    }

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
