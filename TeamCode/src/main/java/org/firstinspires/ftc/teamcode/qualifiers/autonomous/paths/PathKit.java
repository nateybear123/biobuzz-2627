package org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.qualifiers.autonomous.Alliance;

/**
 * Builds the modular paths from canonical RED numbers copied from the Pedro visualizer files in
 * ../json. Every coordinate goes through {@link Alliance}, so blue is generated, never typed.
 *
 * Headings: the visualizer's "constant" and "linear" types are used. Its "reverse" flag only
 * matters for tangential headings; the visualizer's own Java export ignores it for constant/linear,
 * and so does this code.
 */
final class PathKit {
    private PathKit() { }

    /**
     * Direction used when a linear heading change is exactly 180 degrees: -1 = clockwise (Pedro's
     * own linear() choice, e.g. red 270 -> 180 -> 90). Pedro decides this from floating point
     * values, which can flip between red and blue; this code decides it explicitly instead.
     */
    static final double HALF_TURN_SIGN = -1;

    /** Straight line, red coordinates. */
    static Path line(Alliance a, double x0, double y0, double x1, double y1) {
        return Paths.line(a.point(x0, y0), a.point(x1, y1));
    }

    /** Bezier curve through red points {x0, y0, x1, y1, ...}: start, control points in order, end. */
    static Path curve(Alliance a, double... xy) {
        if (xy.length < 6 || xy.length % 2 != 0) throw new IllegalArgumentException("curve needs >= 3 points");
        Pose[] points = new Pose[xy.length / 2];
        for (int i = 0; i < points.length; i++) points[i] = a.point(xy[2 * i], xy[2 * i + 1]);
        return Paths.curve(points);
    }

    /** Constant heading, red degrees. */
    static Path constant(Path path, Alliance a, double redDeg) {
        return path.constant(a.heading(redDeg));
    }

    /** Linear heading from red start to red end degrees, the shorter way (180 = {@link #HALF_TURN_SIGN}). */
    static Path linear(Path path, Alliance a, double redStartDeg, double redEndDeg) {
        return path.heading(linearInterpolator(a.heading(redStartDeg), turnDegrees(redStartDeg, redEndDeg)));
    }

    /** Signed turn in degrees, in (-180, 180], with exactly 180 resolved by {@link #HALF_TURN_SIGN}. */
    static double turnDegrees(double startDeg, double endDeg) {
        double d = ((endDeg - startDeg) % 360 + 360) % 360; // [0, 360)
        if (d > 180) d -= 360;
        if (d == 180) d = 180 * HALF_TURN_SIGN;
        return d;
    }

    private static Interpolator linearInterpolator(double startRad, double turnDeg) {
        final double turn = Math.toRadians(turnDeg);
        return (curve, t) -> Angle.normalize(startRad + turn * curve.pathCompletion(t));
    }
}
