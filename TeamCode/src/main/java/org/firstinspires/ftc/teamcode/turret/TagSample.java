package org.firstinspires.ftc.teamcode.turret;

/**
 * One AprilTag detection, copied out of the Limelight result so the math has no SDK dependency.
 * Position is the tag center in Limelight camera space (firmware 2026.x): right, down, forward,
 * in inches. {@code txDeg} is the horizontal image angle, positive to the right.
 */
public final class TagSample {
    public final int id;
    public final double right, down, forward;
    public final double txDeg;

    public TagSample(int id, double right, double down, double forward, double txDeg) {
        this.id = id;
        this.right = right;
        this.down = down;
        this.forward = forward;
        this.txDeg = txDeg;
    }
}
