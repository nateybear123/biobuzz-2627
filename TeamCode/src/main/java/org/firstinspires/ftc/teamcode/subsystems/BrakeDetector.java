package org.firstinspires.ftc.teamcode.subsystems;

/**
 * "Brake lights": true while the robot's speed is dropping fast enough, and for holdS after, so the
 * light does not flicker. Speed is smoothed first because odometry velocity is noisy.
 */
public final class BrakeDetector {
    private double filtered = Double.NaN, last = Double.NaN, lastTime = Double.NaN;
    private double holdUntil = Double.NEGATIVE_INFINITY;
    private double slowing = 0;

    /** How fast the robot is slowing down right now, in/s per second (0 when speeding up). */
    public double slowing() { return slowing; }

    /**
     * @param speed     robot speed, in/s (NaN = unknown: not braking)
     * @param decel     slowing at least this much counts as braking, in/s per second
     * @param minSpeed  ignore braking below this speed, in/s
     * @param smoothS   speed smoothing time constant, seconds
     * @param holdS     stay on this long after braking stops, seconds
     */
    public boolean update(double now, double speed, double decel, double minSpeed, double smoothS, double holdS) {
        if (!Double.isFinite(speed)) {
            filtered = last = lastTime = Double.NaN;
            slowing = 0;
            return now < holdUntil;
        }
        if (!Double.isFinite(lastTime)) {
            filtered = last = speed;
            lastTime = now;
            return now < holdUntil;
        }
        double dt = now - lastTime;
        if (dt <= 0) return now < holdUntil;
        double a = smoothS > 0 ? dt / (smoothS + dt) : 1;
        filtered += a * (speed - filtered);
        double rate = (filtered - last) / dt;
        slowing = Math.max(0, -rate);
        if (-rate >= decel && filtered >= minSpeed) holdUntil = now + holdS;
        last = filtered;
        lastTime = now;
        return now < holdUntil;
    }
}
