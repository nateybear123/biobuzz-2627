package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths.Flower1Paths;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths.Flower2Paths;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths.GardenPaths;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths.StartingPaths;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths.TransitPaths;

import java.util.function.Function;

/**
 * The modular autonomous map: canonical RED nodes (where the robot stops or turns a module) and the
 * 24 authored edges between them. Every edge is one path from the visualizer files.
 */
public final class AutoLocations {
    private AutoLocations() { }

    /** Canonical red poses. Names are RED field directions; see {@link Alliance} for blue. */
    public enum Node {
        /** Garden-side match start. The visualizer start shows 90 deg but its path holds 270: the robot starts at 270. */
        START(56, 9, 270),
        /** In front of the red AUDIENCE CELL (blue: in front of the blue FAR CELL). Chassis faces away, turret shoots back. */
        SOUTH(56, 24, 270),
        /** In front of the red FAR CELL (blue: in front of the blue AUDIENCE CELL). */
        NORTH(56, 120, 90),
        GARDEN_APPROACH(24, 24, 270),
        GARDEN_INTAKE(10, 9, 270),
        FLOWER1_APPROACH(26, 48, 180),
        FLOWER1_INTAKE(11, 48, 180),
        FLOWER2_APPROACH(48, 120, 90),
        FLOWER2_INTAKE(48, 132, 90),
        PARK(10, 108, 90);

        public final double x, y, headingDeg;

        Node(double x, double y, double headingDeg) {
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
        }

        public Pose pose(Alliance a) { return a.pose(x, y, headingDeg); }

        public boolean isShootingNode() { return this == SOUTH || this == NORTH; }

        /**
         * True if this shooting node faces the alliance's AUDIENCE-side CELL on the real field.
         * Red SOUTH (y 24) faces the audience CELL; blue's canonical SOUTH is physically at y 120.
         */
        public boolean facesAudienceCell(Alliance a) { return a.physicalY(y) < Alliance.FIELD / 2; }
    }

    /** What an edge is for. Route planning only uses TRANSIT and PARK edges. */
    public enum Kind { TRANSIT, INTAKE, RETREAT, PARK, AUTHORING_ONLY }

    /** The staged pickups. */
    public enum Pickup {
        GARDEN("Garden", Node.GARDEN_APPROACH, Node.GARDEN_INTAKE, false),
        FLOWER1("Flower 1", Node.FLOWER1_APPROACH, Node.FLOWER1_INTAKE, true),
        FLOWER2("Flower 2", Node.FLOWER2_APPROACH, Node.FLOWER2_INTAKE, true);

        public final String label;
        public final Node approach, intake;
        /** The flower ramp (FlowerIntakePulley) must be down to collect here. */
        public final boolean needsRamp;

        Pickup(String label, Node approach, Node intake, boolean needsRamp) {
            this.label = label;
            this.approach = approach;
            this.intake = intake;
            this.needsRamp = needsRamp;
        }

        public Edge intakeEdge() { return Edge.find(approach, intake, Kind.INTAKE); }
        public Edge retreatEdge() { return Edge.find(intake, approach, Kind.RETREAT); }

        /** The pickup whose intake endpoint is {@code node}, or null. */
        public static Pickup atIntake(Node node) {
            for (Pickup p : values()) if (p.intake == node) return p;
            return null;
        }
    }

    /** All 24 authored paths. */
    public enum Edge {
        START_TO_SOUTH("Start To South", Node.START, Node.SOUTH, Kind.TRANSIT, StartingPaths::startToSouth),

        SOUTH_TO_GARDEN("South To Garden", Node.SOUTH, Node.GARDEN_APPROACH, Kind.TRANSIT, GardenPaths::southToGarden),
        GARDEN_INTAKE("Garden Intake", Node.GARDEN_APPROACH, Node.GARDEN_INTAKE, Kind.INTAKE, GardenPaths::gardenIntake),
        GARDEN_RETREAT("Garden Retreat", Node.GARDEN_INTAKE, Node.GARDEN_APPROACH, Kind.RETREAT, GardenPaths::gardenRetreat),
        GARDEN_TO_NORTH("Garden To North", Node.GARDEN_APPROACH, Node.NORTH, Kind.TRANSIT, GardenPaths::gardenToNorth),
        NORTH_TO_GARDEN("North To Garden", Node.NORTH, Node.GARDEN_APPROACH, Kind.TRANSIT, GardenPaths::northToGarden),
        GARDEN_TO_SOUTH("Garden To South", Node.GARDEN_APPROACH, Node.SOUTH, Kind.TRANSIT, GardenPaths::gardenToSouth),

        SOUTH_TO_FLOWER1("South To Flower 1", Node.SOUTH, Node.FLOWER1_APPROACH, Kind.TRANSIT, Flower1Paths::southToFlower1),
        FLOWER1_INTAKE("Flower 1 Intake", Node.FLOWER1_APPROACH, Node.FLOWER1_INTAKE, Kind.INTAKE, Flower1Paths::flower1Intake),
        FLOWER1_RETREAT("Flower 1 Retreat", Node.FLOWER1_INTAKE, Node.FLOWER1_APPROACH, Kind.RETREAT, Flower1Paths::flower1Retreat),
        FLOWER1_TO_NORTH("Flower 1 To North", Node.FLOWER1_APPROACH, Node.NORTH, Kind.TRANSIT, Flower1Paths::flower1ToNorth),
        NORTH_TO_FLOWER1("North To Flower 1", Node.NORTH, Node.FLOWER1_APPROACH, Kind.TRANSIT, Flower1Paths::northToFlower1),
        FLOWER1_TO_SOUTH("Flower 1 To South", Node.FLOWER1_APPROACH, Node.SOUTH, Kind.TRANSIT, Flower1Paths::flower1ToSouth),

        SOUTH_TO_FLOWER2("South To Flower 2", Node.SOUTH, Node.FLOWER2_APPROACH, Kind.TRANSIT, Flower2Paths::southToFlower2),
        FLOWER2_INTAKE("Flower 2 Intake", Node.FLOWER2_APPROACH, Node.FLOWER2_INTAKE, Kind.INTAKE, Flower2Paths::flower2Intake),
        FLOWER2_RETREAT("Flower 2 Retreat", Node.FLOWER2_INTAKE, Node.FLOWER2_APPROACH, Kind.RETREAT, Flower2Paths::flower2Retreat),
        FLOWER2_TO_NORTH("Flower 2 To North", Node.FLOWER2_APPROACH, Node.NORTH, Kind.TRANSIT, Flower2Paths::flower2ToNorth),
        NORTH_TO_FLOWER2("North To Flower 2", Node.NORTH, Node.FLOWER2_APPROACH, Kind.TRANSIT, Flower2Paths::northToFlower2),
        FLOWER2_TO_SOUTH("Flower 2 To South", Node.FLOWER2_APPROACH, Node.SOUTH, Kind.TRANSIT, Flower2Paths::flower2ToSouth),

        SOUTH_TO_NORTH("South To North", Node.SOUTH, Node.NORTH, Kind.TRANSIT, TransitPaths::southToNorth),
        NORTH_TO_SOUTH("North To South", Node.NORTH, Node.SOUTH, Kind.TRANSIT, TransitPaths::northToSouth),
        NORTH_TO_PARK("North To Park", Node.NORTH, Node.PARK, Kind.PARK, TransitPaths::northToPark),
        SOUTH_TO_PARK("South To Park", Node.SOUTH, Node.PARK, Kind.PARK, TransitPaths::southToPark),
        /** Only joins the visualizer preview; never planned (park is the end of AUTO). */
        PARK_TO_NORTH("Park To North", Node.PARK, Node.NORTH, Kind.AUTHORING_ONLY, TransitPaths::parkToNorth);

        public final String label;
        public final Node from, to;
        public final Kind kind;
        private final Function<Alliance, Path> factory;
        private final Path[] cache = new Path[2];

        Edge(String label, Node from, Node to, Kind kind, Function<Alliance, Path> factory) {
            this.label = label;
            this.from = from;
            this.to = to;
            this.kind = kind;
            this.factory = factory;
        }

        /** This alliance's path (built once, then reused; Pedro paths are immutable). */
        public Path path(Alliance a) {
            int i = a.ordinal();
            if (cache[i] == null) cache[i] = factory.apply(a);
            return cache[i];
        }

        public static Edge find(Node from, Node to, Kind kind) {
            for (Edge e : values()) if (e.from == from && e.to == to && e.kind == kind) return e;
            throw new IllegalStateException("No " + kind + " edge " + from + " -> " + to);
        }
    }
}
