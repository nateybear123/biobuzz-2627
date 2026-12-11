package org.firstinspires.ftc.teamcode.dashboard;

import com.pedropathing.math.Pose;

/**
 * Recent robot positions for the Slothboard trail, stored in the FTC field frame. Pedro 3 has no
 * pose history of its own, so keep one of these per OpMode and {@link #add} the follower pose
 * every loop.
 */
public final class PoseHistory {
    /** Skip points closer than this to the last one (inches), so a parked robot keeps its trail. */
    private static final double MIN_SPACING = 0.5;
    /** A larger jump is a pose reset, not motion: start a new trail. */
    private static final double RESET_JUMP = 12.0;

    private final double[] xs, ys;
    private int start, size;

    public PoseHistory() { this(500); }

    public PoseHistory(int capacity) {
        xs = new double[capacity];
        ys = new double[capacity];
    }

    /** @param pedroPose follower pose, Pedro frame */
    public void add(Pose pedroPose) {
        double x = PedroDrawing.fieldX(pedroPose), y = PedroDrawing.fieldY(pedroPose);
        if (!Double.isFinite(x) || !Double.isFinite(y)) return;
        if (size > 0) {
            int last = (start + size - 1) % xs.length;
            double d = Math.hypot(x - xs[last], y - ys[last]);
            if (d < MIN_SPACING) return;
            if (d > RESET_JUMP) clear();
        }
        int i = (start + size) % xs.length;
        xs[i] = x;
        ys[i] = y;
        if (size < xs.length) size++;
        else start = (start + 1) % xs.length;
    }

    public void clear() {
        start = 0;
        size = 0;
    }

    public int size() { return size; }

    /** Oldest-first copies, FTC field frame. */
    public double[] xs() { return ordered(xs); }
    public double[] ys() { return ordered(ys); }

    private double[] ordered(double[] ring) {
        double[] out = new double[size];
        for (int k = 0; k < size; k++) out[k] = ring[(start + k) % ring.length];
        return out;
    }
}
