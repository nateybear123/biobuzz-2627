package org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.qualifiers.autonomous.Alliance;

/**
 * The leave autos (LeaveAuto, newLeaveAuto): one straight drive from the far wall to the park zone.
 * Numbers are the canonical RED values from the visualizer export of "Leave Auto.pp.json"
 * (2026-12-20, second version); {@link Alliance} rotates them for BLUE. Save that project into
 * ../json to keep it with the others. The export gives the start heading as 90, but its path holds
 * 270 from the first instant, so the robot starts at 270 (same as the modular START).
 *
 * Not an edge of the modular map (AutoLocations): it starts where no modular path goes, and its end
 * is drawn 3.0 in closer to the red wall than a 17.5 in robot fits, so the robot stops against the wall.
 */
public final class LeavePaths {
    private LeavePaths() { }

    public static final double START_X = 31.7537, START_Y = 132.6599, END_X = 5.7858, END_Y = 112.0146, HEADING_DEG = 270;

    /** Where the robot is placed before INIT. */
    public static Pose start(Alliance a) { return a.pose(START_X, START_Y, HEADING_DEG); }

    /** "To Park": (31.7537, 132.6599) -> (5.7858, 112.0146), control points none, heading constant 270. */
    public static Path toPark(Alliance a) {
        return PathKit.constant(PathKit.line(a, START_X, START_Y, END_X, END_Y), a, HEADING_DEG);
    }
}
