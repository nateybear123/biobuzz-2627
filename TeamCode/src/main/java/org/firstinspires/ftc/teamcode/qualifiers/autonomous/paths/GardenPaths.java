package org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.qualifiers.autonomous.Alliance;

/**
 * GENERATED from "../json/Red Modular - Garden.pp.json" (visualizer project start (56, 24)). Numbers are the canonical RED
 * values exactly as saved in the visualizer; {@link Alliance} rotates them for BLUE.
 * If you change a path in the visualizer, change the same numbers here (or regenerate) and run the
 * unit tests: they check that every path still starts and ends on its node in AutoLocations.
 */
public final class GardenPaths {
    private GardenPaths() { }

    /** "South To Garden": (56, 24) -> (24, 24), control points none, heading constant 270. */
    public static Path southToGarden(Alliance a) {
        return PathKit.constant(PathKit.line(a, 56, 24, 24, 24), a, 270);
    }

    /** "Garden Intake": (24, 24) -> (10, 9), control points (10, 24) (10, 18), heading constant 270. */
    public static Path gardenIntake(Alliance a) {
        return PathKit.constant(PathKit.curve(a, 24, 24, 10, 24, 10, 18, 10, 9), a, 270);
    }

    /** "Garden Retreat": (10, 9) -> (24, 24), control points (10, 18) (10, 24), heading constant 270. */
    public static Path gardenRetreat(Alliance a) {
        return PathKit.constant(PathKit.curve(a, 10, 9, 10, 18, 10, 24, 24, 24), a, 270);
    }

    /** "Garden to North": (24, 24) -> (56, 120), control points (20, 48) (10, 120), heading linear 270 -> 90. */
    public static Path gardenToNorth(Alliance a) {
        return PathKit.linear(PathKit.curve(a, 24, 24, 20, 48, 10, 120, 56, 120), a, 270, 90);
    }

    /** "North to Garden": (56, 120) -> (24, 24), control points (10, 120) (20, 48), heading linear 90 -> 270. */
    public static Path northToGarden(Alliance a) {
        return PathKit.linear(PathKit.curve(a, 56, 120, 10, 120, 20, 48, 24, 24), a, 90, 270);
    }

    /** "Garden to South": (24, 24) -> (56, 24), control points none, heading constant 270. */
    public static Path gardenToSouth(Alliance a) {
        return PathKit.constant(PathKit.line(a, 24, 24, 56, 24), a, 270);
    }
}
