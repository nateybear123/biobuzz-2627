package org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.qualifiers.autonomous.Alliance;

/**
 * GENERATED from "../json/Red Modular - Flower 1.pp.json" (visualizer project start (56, 24)). Numbers are the canonical RED
 * values exactly as saved in the visualizer; {@link Alliance} rotates them for BLUE.
 * If you change a path in the visualizer, change the same numbers here (or regenerate) and run the
 * unit tests: they check that every path still starts and ends on its node in AutoLocations.
 */
public final class Flower1Paths {
    private Flower1Paths() { }

    /** "South To Flower 1": (56, 24) -> (26, 48), control points (26, 24), heading linear 270 -> 180. */
    public static Path southToFlower1(Alliance a) {
        return PathKit.linear(PathKit.curve(a, 56, 24, 26, 24, 26, 48), a, 270, 180);
    }

    /** "Flower 1 Intake": (26, 48) -> (11, 48), control points none, heading constant 180. */
    public static Path flower1Intake(Alliance a) {
        return PathKit.constant(PathKit.line(a, 26, 48, 11, 48), a, 180);
    }

    /** "Flower 1 Retreat": (11, 48) -> (26, 48), control points none, heading constant 180. */
    public static Path flower1Retreat(Alliance a) {
        return PathKit.constant(PathKit.line(a, 11, 48, 26, 48), a, 180);
    }

    /** "Flower 1 To North": (26, 48) -> (56, 120), control points (20, 72) (18, 120) (38, 120), heading linear 180 -> 90. */
    public static Path flower1ToNorth(Alliance a) {
        return PathKit.linear(PathKit.curve(a, 26, 48, 20, 72, 18, 120, 38, 120, 56, 120), a, 180, 90);
    }

    /** "North To Flower 1": (56, 120) -> (26, 48), control points (38, 120) (18, 120) (20, 72), heading linear 90 -> 180. */
    public static Path northToFlower1(Alliance a) {
        return PathKit.linear(PathKit.curve(a, 56, 120, 38, 120, 18, 120, 20, 72, 26, 48), a, 90, 180);
    }

    /** "Flower 1 To South": (26, 48) -> (56, 24), control points (26, 24), heading linear 180 -> 270. */
    public static Path flower1ToSouth(Alliance a) {
        return PathKit.linear(PathKit.curve(a, 26, 48, 26, 24, 56, 24), a, 180, 270);
    }
}
