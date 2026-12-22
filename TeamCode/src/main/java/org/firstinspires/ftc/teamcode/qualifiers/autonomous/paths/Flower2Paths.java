package org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.qualifiers.autonomous.Alliance;

/**
 * GENERATED from "../json/Red Modular - Flower 2.pp.json" (visualizer project start (56, 24)). Numbers are the canonical RED
 * values exactly as saved in the visualizer; {@link Alliance} rotates them for BLUE.
 * If you change a path in the visualizer, change the same numbers here (or regenerate) and run the
 * unit tests: they check that every path still starts and ends on its node in AutoLocations.
 */
public final class Flower2Paths {
    private Flower2Paths() { }

    /** "South To Flower 2": (56, 24) -> (48, 120), control points (10, 24) (10, 120), heading linear 270 -> 90. */
    public static Path southToFlower2(Alliance a) {
        return PathKit.linear(PathKit.curve(a, 56, 24, 10, 24, 10, 120, 48, 120), a, 270, 90);
    }

    /** "Flower 2 Intake": (48, 120) -> (48, 134), control points none, heading constant 90. */
    public static Path flower2Intake(Alliance a) {
        return PathKit.constant(PathKit.line(a, 48, 120, 48, 134), a, 90);
    }

    /** "Flower 2 Retreat": (48, 134) -> (48, 120), control points none, heading constant 90. */
    public static Path flower2Retreat(Alliance a) {
        return PathKit.constant(PathKit.line(a, 48, 134, 48, 120), a, 90);
    }

    /** "Flower 2 To North": (48, 120) -> (56, 120), control points none, heading constant 90. */
    public static Path flower2ToNorth(Alliance a) {
        return PathKit.constant(PathKit.line(a, 48, 120, 56, 120), a, 90);
    }

    /** "North To Flower 2": (56, 120) -> (48, 120), control points none, heading constant 90. */
    public static Path northToFlower2(Alliance a) {
        return PathKit.constant(PathKit.line(a, 56, 120, 48, 120), a, 90);
    }

    /** "Flower 2 To South": (48, 120) -> (56, 24), control points (10, 120) (10, 24), heading linear 90 -> 270. */
    public static Path flower2ToSouth(Alliance a) {
        return PathKit.linear(PathKit.curve(a, 48, 120, 10, 120, 10, 24, 56, 24), a, 90, 270);
    }
}
