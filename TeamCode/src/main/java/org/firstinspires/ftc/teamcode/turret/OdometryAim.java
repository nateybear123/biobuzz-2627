package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

/** Pure geometry: robot pose plus a goal point gives a turret angle and a distance. */
public final class OdometryAim {
    private OdometryAim() { }

    public static double pivotX(double x, double heading) {
        return x + TurretConfig.PIVOT_FORWARD * Math.cos(heading) - TurretConfig.PIVOT_LEFT * Math.sin(heading);
    }

    public static double pivotY(double y, double heading) {
        return y + TurretConfig.PIVOT_FORWARD * Math.sin(heading) + TurretConfig.PIVOT_LEFT * Math.cos(heading);
    }

    /** Turret angle relative to robot forward (CCW positive) that points at the goal, or NaN. */
    public static double bearing(double x, double y, double heading, double goalX, double goalY) {
        double dx = goalX - pivotX(x, heading);
        double dy = goalY - pivotY(y, heading);
        if (!Double.isFinite(dx) || !Double.isFinite(dy) || Math.hypot(dx, dy) < 0.01) return Double.NaN;
        return wrap(Math.atan2(dy, dx) - heading);
    }

    /** Horizontal distance from the turret pivot to the goal. */
    public static double distance(double x, double y, double heading, double goalX, double goalY) {
        return Math.hypot(goalX - pivotX(x, heading), goalY - pivotY(y, heading));
    }

    public static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    /** Pick the equivalent angle inside the cable limits closest to the current angle, or NaN. */
    public static double reachable(double desired, double current) {
        double min = TurretConfig.minAngle(), max = TurretConfig.maxAngle();
        if (!Double.isFinite(desired) || !Double.isFinite(current)
                || !Double.isFinite(min) || !Double.isFinite(max)) return Double.NaN;
        double turn = 2 * Math.PI;
        double low = Math.ceil((min - desired) / turn);
        double high = Math.floor((max - desired) / turn);
        if (low > high) return Double.NaN;
        double k = Math.max(low, Math.min(high, Math.rint((current - desired) / turn)));
        return desired + k * turn;
    }
}
