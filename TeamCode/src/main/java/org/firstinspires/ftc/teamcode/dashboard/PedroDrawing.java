package org.firstinspires.ftc.teamcode.dashboard;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.turret.FieldFrame;

/**
 * Draws Pedro poses and paths on the Slothboard field. Pedro poses use Pedro's corner-origin
 * frame; Slothboard's field uses the FTC frame (origin at center), so everything goes through
 * {@link FieldFrame}, the same conversion the turret and start poses use.
 *
 * <p>Usual call, once per loop: {@code PedroDrawing.drawFollower(follower, history)}.
 */
public final class PedroDrawing {
    private PedroDrawing() { }

    public static final double ROBOT_RADIUS = 9.0; // inches, about an 18 in robot
    public static final String ROBOT_COLOR = "#3F51B5";
    public static final String HISTORY_COLOR = "#4CAF50";
    public static final String PATH_COLOR = "#FF9800";
    public static final String TARGET_COLOR = "#E91E63";

    private static Path cachedPath;
    private static double[] cachedXs, cachedYs;

    public static double fieldX(Pose pedro) { return FieldFrame.ftcX(pedro.x(), pedro.y()); }
    public static double fieldY(Pose pedro) { return FieldFrame.ftcY(pedro.x(), pedro.y()); }

    /**
     * Everything for one loop: pose history, the path being followed with the closest point on it,
     * the robot with its heading, and graphable pose values (Pedro frame, heading in degrees).
     * Adds the current pose to {@code history}.
     */
    public static void drawFollower(Follower follower, PoseHistory history) {
        Pose pose = follower.pose();
        history.add(pose);
        Canvas field = SlothboardTelemetry.field();
        drawHistory(field, history);
        if (follower.following()) {
            Path path = follower.currentPath();
            if (path != null) drawPath(field, path, PATH_COLOR);
            Pose closest = follower.closestPose();
            if (closest != null) {
                field.setStroke(TARGET_COLOR);
                field.strokeCircle(fieldX(closest), fieldY(closest), 1.5);
            }
        }
        drawRobot(field, pose, ROBOT_COLOR);

        SlothboardTelemetry.put("pose x (pedro in)", pose.x());
        SlothboardTelemetry.put("pose y (pedro in)", pose.y());
        SlothboardTelemetry.put("heading (deg)", Math.toDegrees(pose.heading()));
        SlothboardTelemetry.put("follower mode", follower.mode());
        if (follower.following()) SlothboardTelemetry.put("path completion", follower.completion());
    }

    /** Circle with a line from the center to the edge showing which way the robot faces. */
    public static void drawRobot(Canvas field, Pose pedroPose, String color) {
        double x = fieldX(pedroPose), y = fieldY(pedroPose);
        if (!Double.isFinite(x) || !Double.isFinite(y)) return;
        double heading = FieldFrame.ftcHeading(pedroPose.heading());
        field.setStrokeWidth(1);
        field.setStroke(color);
        field.strokeCircle(x, y, ROBOT_RADIUS);
        field.strokeLine(x, y, x + ROBOT_RADIUS * Math.cos(heading), y + ROBOT_RADIUS * Math.sin(heading));
    }

    public static void drawHistory(Canvas field, PoseHistory history) {
        if (history.size() < 2) return;
        field.setStrokeWidth(1);
        field.setStroke(HISTORY_COLOR);
        field.strokePolyline(history.xs(), history.ys());
    }

    /**
     * A whole Pedro path (a single curve or a chain built with {@code Paths.path(...)}). Use it
     * for planned autonomous paths too, before they are followed.
     */
    public static void drawPath(Canvas field, Path path, String color) {
        if (path != cachedPath) { // Sampling is cached: paths don't change once built.
            int n = (int) Math.max(20, Math.min(200, path.curve.length() / 2));
            cachedXs = new double[n + 1];
            cachedYs = new double[n + 1];
            for (int i = 0; i <= n; i++) {
                Vector2D p = path.curve.get((double) i / n);
                cachedXs[i] = FieldFrame.ftcX(p.x(), p.y());
                cachedYs[i] = FieldFrame.ftcY(p.x(), p.y());
            }
            cachedPath = path;
        }
        field.setStrokeWidth(1);
        field.setStroke(color);
        field.strokePolyline(cachedXs, cachedYs);
        int last = cachedXs.length - 1;
        field.strokeCircle(cachedXs[last], cachedYs[last], 1.0);
    }
}
