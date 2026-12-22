package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Debounced "4 balls held": becomes true after the ball has been seen for fullAfterS without a
 * break, and false after it has been missing for emptyAfterS without a break.
 */
public final class FourBallDetector {
    private boolean full;
    private boolean lastSeen;
    private double since = Double.NaN;

    public boolean update(double now, boolean seen, double fullAfterS, double emptyAfterS) {
        if (Double.isNaN(since) || seen != lastSeen) {
            since = now;
            lastSeen = seen;
        }
        double held = now - since;
        if (seen && held >= fullAfterS) full = true;
        else if (!seen && held >= emptyAfterS) full = false;
        return full;
    }

    public boolean full() { return full; }
}
