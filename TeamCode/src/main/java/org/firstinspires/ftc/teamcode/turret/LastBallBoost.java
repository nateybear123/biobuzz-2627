package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

/**
 * Extra flywheel speed for the last ball of a volley. There are no ball sensors, so "last ball" is
 * timed: once the blocker has been open LAST_BALL_BOOST_AFTER_S in this volley, the boost is added
 * until the volley ends. A volley ends when the blocker stays closed for VOLLEY_GAP_S.
 */
public final class LastBallBoost {
    private double openSeconds, lastTime = Double.NaN, closedSince = Double.NaN;

    private double boost = Double.NaN, afterS = Double.NaN, firstBall = 0;

    /** Call once per loop with the blocker state; returns the ticks/s to add to the target. */
    public double update(double now, boolean blockerOpen) {
        return update(now, blockerOpen, ShooterConfig.LAST_BALL_BOOST, ShooterConfig.LAST_BALL_BOOST_AFTER_S,
                ShooterConfig.FIRST_BALL_OFFSET);
    }

    /**
     * Same, with its own settings (AUTO uses ModularAutoConfig's, TeleOp ShooterConfig's). Returns
     * {@code firstBall} (usually negative) until the boost starts, so the flywheel waits for ball 1
     * at a lower speed, then {@code boost} for the rest of the volley.
     */
    public double update(double now, boolean blockerOpen, double boost, double afterS, double firstBall) {
        this.boost = boost;
        this.afterS = afterS;
        this.firstBall = Double.isFinite(firstBall) ? firstBall : 0;
        double dt = Double.isFinite(lastTime) ? Math.max(0, now - lastTime) : 0;
        lastTime = now;
        if (blockerOpen) {
            openSeconds += dt;
            closedSince = Double.NaN;
        } else {
            if (Double.isNaN(closedSince)) closedSince = now;
            if (now - closedSince >= ShooterConfig.VOLLEY_GAP_S) openSeconds = 0;
        }
        return active() ? boost : firstBall;
    }

    public boolean active() {
        return openSeconds > 0 && openSeconds >= afterS;
    }

    /** Seconds the blocker has been open in this volley. */
    public double openSeconds() { return openSeconds; }
}
