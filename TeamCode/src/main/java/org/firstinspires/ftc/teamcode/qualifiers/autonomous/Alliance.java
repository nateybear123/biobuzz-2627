package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

/**
 * Red is the canonical frame for every modular path (Pedro visualizer frame: red wall x = 0,
 * audience wall y = 0, inches, degrees counterclockwise from +x).
 *
 * BLUE is RED rotated 180 degrees about the field center (72, 72):
 *   x -> 144 - x, y -> 144 - y, heading -> heading + 180.
 * The competition manual (TU13, section 9) puts the two GARDENs in opposite corners of the field,
 * so the field is rotationally symmetric, not mirrored. (oldauto/AutoPaths mirrors; that was wrong
 * for blue and is left untouched as a fallback reference.)
 *
 * A rotation keeps turn direction, so a red linear heading change keeps the same sign on blue.
 *
 * Naming: node names (SOUTH, NORTH, ...) are CANONICAL red names. Canonical SOUTH on blue is the
 * physical north end of the field. Use {@link #physicalY} when a decision depends on the real field
 * side (e.g. which CELL a shooting node faces).
 */
public enum Alliance {
    RED, BLUE;

    public static final double FIELD = 144.0;

    public boolean blue() { return this == BLUE; }

    public double x(double redX, double redY) { return this == RED ? redX : FIELD - redX; }

    public double y(double redX, double redY) { return this == RED ? redY : FIELD - redY; }

    /** Physical field y (Pedro frame) of a canonical red point; y < 72 is the audience half. */
    public double physicalY(double redY) { return this == RED ? redY : FIELD - redY; }

    /** Canonical red heading in degrees to this alliance's heading in radians, normalized to [0, 2pi). */
    public double heading(double redHeadingDeg) {
        double deg = this == RED ? redHeadingDeg : redHeadingDeg + 180.0;
        return Angle.normalize(Math.toRadians(deg));
    }

    /** Canonical red pose (inches, degrees) to this alliance's Pedro pose. */
    public Pose pose(double redX, double redY, double redHeadingDeg) {
        return new Pose(x(redX, redY), y(redX, redY), heading(redHeadingDeg));
    }

    /** A Bezier control point or endpoint; Pedro ignores its heading. */
    public Pose point(double redX, double redY) {
        return new Pose(x(redX, redY), y(redX, redY), 0);
    }

    public Alliance other() { return this == RED ? BLUE : RED; }
}
