package org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.qualifiers.autonomous.Alliance;

/**
 * GENERATED from "../json/Starting.pp.json" (visualizer project start (56, 9)). Numbers are the canonical RED
 * values exactly as saved in the visualizer; {@link Alliance} rotates them for BLUE.
 * If you change a path in the visualizer, change the same numbers here (or regenerate) and run the
 * unit tests: they check that every path still starts and ends on its node in AutoLocations.
 */
public final class StartingPaths {
    private StartingPaths() { }

    /** "Start to South": (56, 9) -> (56, 24), control points none, heading constant 270. */
    public static Path startToSouth(Alliance a) {
        return PathKit.constant(PathKit.line(a, 56, 9, 56, 24), a, 270);
    }
}
