package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Edge;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Kind;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Node;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Pickup;
import org.firstinspires.ftc.teamcode.turret.AimConfig;
import org.firstinspires.ftc.teamcode.turret.FieldFrame;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

/** Path library, blue rotation, continuity, clearance, routing and plan validation (host JVM). */
public class ModularAutoTest {
    private static final double EPS = 1e-6;
    private static final double ROBOT = 17.5;
    /** Approximate HIVE footprint from the handoff (x 46-98, y 48-96). MEASURE the real one. */
    private static final double[] HIVE = {46, 98, 48, 96};

    private static double headingDiffDeg(double a, double b) {
        return Math.toDegrees(Math.abs(Angle.normalizeSigned(a - b)));
    }

    private static void assertPose(String what, Pose expected, Pose actual, boolean checkHeading) {
        assertEquals(what + " x", expected.x(), actual.x(), EPS);
        assertEquals(what + " y", expected.y(), actual.y(), EPS);
        if (checkHeading) assertEquals(what + " heading", 0, headingDiffDeg(expected.heading(), actual.heading()), 1e-4);
    }

    @Test public void libraryHas24Edges() {
        assertEquals(24, Edge.values().length);
    }

    @Test public void teleOpStartPoseMatchesAutoForBothAlliances() {
        boolean savedBlue = AimConfig.BLUE_ALLIANCE;
        try {
            for (Alliance alliance : Alliance.values()) {
                AimConfig.BLUE_ALLIANCE = alliance.blue();
                assertTrue(alliance + " start pose must be configured", AimConfig.startPoseSet());
                double x = AimConfig.startX(), y = AimConfig.startY();
                Pose teleOpStart = new Pose(FieldFrame.pedroX(x, y), FieldFrame.pedroY(x, y),
                        FieldFrame.pedroHeading(AimConfig.startHeading()));
                assertPose(alliance + " TeleOp / auto START", Node.START.pose(alliance), teleOpStart, true);
            }
        } finally {
            AimConfig.BLUE_ALLIANCE = savedBlue;
        }
    }

    @Test public void everyEdgeStartsAndEndsOnItsNodesBothAlliances() {
        for (Alliance a : Alliance.values()) {
            for (Edge e : Edge.values()) {
                Path p = e.path(a);
                assertPose(a + " " + e + " start", e.from.pose(a), p.get(0), true);
                assertPose(a + " " + e + " end", e.to.pose(a), p.endPose(), true);
            }
        }
    }

    @Test public void blueIsRedRotated180AlongTheWholePath() {
        for (Edge e : Edge.values()) {
            Path red = e.path(Alliance.RED), blue = e.path(Alliance.BLUE);
            for (int i = 0; i <= 20; i++) {
                double t = i / 20.0;
                Pose r = red.get(t), b = blue.get(t);
                assertEquals(e + " x@" + t, 144 - r.x(), b.x(), EPS);
                assertEquals(e + " y@" + t, 144 - r.y(), b.y(), EPS);
                assertEquals(e + " h@" + t, 180, headingDiffDeg(r.heading(), b.heading()), 1e-4);
            }
        }
    }

    @Test public void allianceTransformTwiceIsIdentity() {
        Alliance b = Alliance.BLUE;
        double x = 26, y = 48;
        assertEquals(x, b.x(b.x(x, y), b.y(x, y)), EPS);
        assertEquals(y, b.y(b.x(x, y), b.y(x, y)), EPS);
        assertEquals(0, headingDiffDeg(Math.toRadians(180), b.heading(180) + Math.PI), 1e-9);
        // Handoff table spot checks.
        assertPose("blue START", new Pose(88, 135, Math.toRadians(90)), Node.START.pose(b), true);
        assertPose("blue PARK", new Pose(134, 36, Math.toRadians(270)), Node.PARK.pose(b), true);
        assertPose("blue FLOWER1_INTAKE", new Pose(135, 96, 0), Node.FLOWER1_INTAKE.pose(b), true);
    }

    /** Exact 180-degree turns go the same (clockwise) way on both alliances, not by rounding luck. */
    @Test public void halfTurnsAreDeterministic() {
        Path red = Edge.SOUTH_TO_NORTH.path(Alliance.RED), blue = Edge.SOUTH_TO_NORTH.path(Alliance.BLUE);
        // pathCompletion is by arc length, so sample the midpoint heading by geometry: red passes west (180).
        double redMid = Math.toDegrees(red.heading(0.5)), blueMid = Math.toDegrees(blue.heading(0.5));
        assertTrue("red should turn through west, got " + redMid, redMid > 90 && redMid < 270);
        assertTrue("blue should turn through east, got " + blueMid, blueMid < 90 || blueMid > 270);
    }

    /** Swept 17.5 in square footprint: inside the walls and clear of the approximate HIVE box. */
    @Test public void sweptFootprintStaysInFieldAndOffHive() {
        for (Alliance a : Alliance.values()) {
            for (Edge e : Edge.values()) {
                Path p = e.path(a);
                double wall = Double.POSITIVE_INFINITY, hive = Double.POSITIVE_INFINITY;
                for (int i = 0; i <= 200; i++) {
                    Pose pose = p.get(i / 200.0);
                    for (double[] c : corners(pose)) {
                        wall = Math.min(wall, Math.min(Math.min(c[0], c[1]), Math.min(144 - c[0], 144 - c[1])));
                    }
                    hive = Math.min(hive, squareToBox(pose));
                }
                assertTrue(a + " " + e + " wall clearance " + wall, wall >= 0.2);
                assertTrue(a + " " + e + " HIVE clearance " + hive, hive >= 5.0);
            }
        }
    }

    private static double[][] corners(Pose p) {
        double h = ROBOT / 2, c = Math.cos(p.heading()), s = Math.sin(p.heading());
        double[][] out = new double[4][];
        int k = 0;
        for (int sx = -1; sx <= 1; sx += 2)
            for (int sy = -1; sy <= 1; sy += 2)
                out[k++] = new double[]{p.x() + h * (sx * c - sy * s), p.y() + h * (sx * s + sy * c)};
        return out;
    }

    /** Lower bound on distance from the robot square to the HIVE box (uses the bounding circle). */
    private static double squareToBox(Pose p) {
        double dx = Math.max(Math.max(HIVE[0] - p.x(), 0), p.x() - HIVE[1]);
        double dy = Math.max(Math.max(HIVE[2] - p.y(), 0), p.y() - HIVE[3]);
        return Math.hypot(dx, dy) - ROBOT / 2 * Math.sqrt(2);
    }

    @Test public void shootingNodesFaceTheRightCellPerAlliance() {
        assertTrue(Node.SOUTH.facesAudienceCell(Alliance.RED));
        assertFalse(Node.NORTH.facesAudienceCell(Alliance.RED));
        assertFalse(Node.SOUTH.facesAudienceCell(Alliance.BLUE));
        assertTrue(Node.NORTH.facesAudienceCell(Alliance.BLUE));
    }

    /**
     * No side shots: each shooting node is straight in front of the CELL it is used for (within
     * 10 degrees of the HIVE's north/south axis, using the turret's own AimConfig HIVE geometry),
     * for both alliances, and the CELL it is NOT used for is much farther away.
     */
    @Test public void shootingNodesAreInFrontOfTheirCell() {
        boolean savedBlue = org.firstinspires.ftc.teamcode.turret.AimConfig.BLUE_ALLIANCE;
        try {
            for (Alliance a : Alliance.values()) {
                org.firstinspires.ftc.teamcode.turret.AimConfig.BLUE_ALLIANCE = a.blue();
                for (Node node : new Node[]{Node.SOUTH, Node.NORTH}) {
                    boolean audience = node.facesAudienceCell(a);
                    double[] cell = cellPedro(audience), other = cellPedro(!audience);
                    Pose p = node.pose(a);
                    double dx = cell[0] - p.x(), dy = cell[1] - p.y();
                    double offAxisDeg = Math.toDegrees(Math.atan2(Math.abs(dx), Math.abs(dy)));
                    assertTrue(a + " " + node + " is " + offAxisDeg + " deg off the CELL axis", offAxisDeg <= 10);
                    // Node is on the outer side of its CELL (not between the CELLs).
                    assertTrue(a + " " + node + " outside", Math.abs(p.y() - 72) > Math.abs(cell[1] - 72));
                    double dOther = Math.hypot(other[0] - p.x(), other[1] - p.y());
                    assertTrue(a + " " + node + " nearer the wrong CELL", dOther > Math.hypot(dx, dy) + 20);
                }
            }
        } finally {
            org.firstinspires.ftc.teamcode.turret.AimConfig.BLUE_ALLIANCE = savedBlue;
        }
    }

    /** This alliance's CELL aim point in the Pedro frame. */
    private static double[] cellPedro(boolean audience) {
        double fx = org.firstinspires.ftc.teamcode.turret.AimConfig.goalX(audience, false);
        double fy = org.firstinspires.ftc.teamcode.turret.AimConfig.goalY();
        return new double[]{org.firstinspires.ftc.teamcode.turret.FieldFrame.pedroX(fx, fy),
                org.firstinspires.ftc.teamcode.turret.FieldFrame.pedroY(fx, fy)};
    }

    @Test public void routesUseOnlyLegalEdgesAndChainSmoothly() {
        RoutePlanner planner = new RoutePlanner(Alliance.RED);
        assertEquals(Arrays.asList(Edge.SOUTH_TO_GARDEN, Edge.GARDEN_INTAKE), planner.route(Node.SOUTH, Node.GARDEN_INTAKE));
        assertEquals(1, planner.chains(planner.route(Node.SOUTH, Node.GARDEN_INTAKE)).size());
        assertEquals(Arrays.asList(Edge.GARDEN_RETREAT, Edge.GARDEN_TO_SOUTH), planner.route(Node.GARDEN_INTAKE, Node.SOUTH));
        assertEquals(1, planner.chains(planner.route(Node.GARDEN_INTAKE, Node.SOUTH)).size());
        // A right-angle corner is a stop.
        assertEquals(2, planner.chains(planner.route(Node.NORTH, Node.GARDEN_INTAKE)).size());
        // Flowers: the ramp must move, so never chained into or out of the flower.
        assertEquals(2, planner.chains(planner.route(Node.NORTH, Node.FLOWER2_INTAKE)).size());
        assertEquals(Edge.FLOWER1_RETREAT, planner.route(Node.FLOWER1_INTAKE, Node.NORTH).get(0));
        assertNull(planner.route(Node.PARK, Node.SOUTH));

        for (Node from : Node.values()) {
            for (Node to : Node.values()) {
                if (from == Node.PARK || to == Node.START) continue;
                List<Edge> route = planner.route(from, to);
                assertNotNull(from + " -> " + to, route);
                Node at = from;
                for (int i = 0; i < route.size(); i++) {
                    Edge e = route.get(i);
                    assertEquals("continuity " + from + " -> " + to, at, e.from);
                    at = e.to;
                    assertFalse(e.kind == Kind.AUTHORING_ONLY);
                    if (e.kind == Kind.INTAKE) assertEquals("intake only last", route.size() - 1, i);
                    if (e.kind == Kind.RETREAT) assertEquals("retreat only first", 0, i);
                }
                assertEquals(to, at);
            }
        }
    }

    @Test public void planValidation() {
        AutoPlan plan = new AutoPlan();
        assertTrue(plan.errors().isEmpty());
        assertEquals(16, plan.maxPollen());
        for (AutoPlan.Preset p : AutoPlan.Preset.values()) {
            plan.apply(p);
            assertTrue(p + " " + plan.errors(), plan.errors().isEmpty());
        }
        plan.pickups.clear();
        plan.pickups.addAll(Arrays.asList(Pickup.GARDEN, Pickup.GARDEN));
        assertFalse(plan.errors().isEmpty());
        plan.apply(AutoPlan.Preset.SAFE);
        plan.shootPreloads = false;
        assertFalse("pickup while holding 4 preloads", plan.errors().isEmpty());
    }

    // ---------------------------------------------------------------- POLLEN capacity

    @Test public void pollenNeverExceedsCapacity() {
        PollenEstimate p = new PollenEstimate();
        assertEquals(4, p.held());
        assertFalse("starts full: no pickup", p.pickupAllowed());
        assertFalse(p.onPickup());
        assertEquals(4, p.held());

        // Interrupted volley: whole per-ball intervals only, rounded DOWN (1.5 s for 4 -> 0.375 s/ball).
        assertEquals(2, p.onFeed(0.80, 1.5));
        assertEquals(2, p.held());
        assertFalse("still holding: pickup refused", p.onPickup());
        assertEquals(2, p.held());

        // Full remaining feed time launches the rest.
        assertEquals(2, p.onFeed(p.feedSecondsNeeded(1.5), 1.5));
        assertTrue(p.pickupAllowed());
        assertTrue(p.onPickup());
        assertEquals(4, p.held());
        assertEquals(4, p.launched());

        // Nothing can push it outside 0..4.
        assertEquals(0, p.onFeed(0, 1.5));
        assertEquals(0, p.onFeed(-5, 1.5));
        assertEquals(4, p.onFeed(100, 1.5));
        assertEquals(0, p.onFeed(100, 1.5));
        assertEquals(0, p.held());
    }

    @Test public void pollenRandomSequencesStayInRange() {
        java.util.Random r = new java.util.Random(3540);
        for (int run = 0; run < 2000; run++) {
            PollenEstimate p = new PollenEstimate();
            for (int i = 0; i < 12; i++) {
                if (r.nextBoolean()) p.onPickup();
                else p.onFeed(r.nextDouble() * 2.5, 1.5);
                assertTrue(p.held() >= 0 && p.held() <= PollenEstimate.CAPACITY);
            }
        }
    }

    // ---------------------------------------------------------------- Plan and estimates

    @Test public void defaultOrderIsFlower1Flower2Garden() {
        assertEquals(Arrays.asList(Pickup.GARDEN, Pickup.FLOWER2, Pickup.FLOWER1), AutoPlan.Preset.FULL.pickups);
        assertEquals(Arrays.asList(Pickup.FLOWER1, Pickup.FLOWER2, Pickup.GARDEN), AutoPlan.Preset.DEFAULT.pickups);
        assertEquals(AutoPlan.Preset.DEFAULT, new AutoPlan().preset());
        assertFalse(new AutoPlan().driveOnly);
    }

    @Test public void parkEstimateIncludesFlowerRetreat() {
        RoutePlanner planner = new RoutePlanner(Alliance.RED);
        double fromIntake = planner.parkSeconds(Node.FLOWER2_INTAKE);
        double fromApproach = planner.parkSeconds(Node.FLOWER2_APPROACH);
        double retreat = planner.routeSeconds(Arrays.asList(Edge.FLOWER2_RETREAT));
        assertEquals(fromApproach + retreat, fromIntake, 1e-9);
        assertEquals("ramp rises while driving: no wait after the retreat",
                planner.legSeconds(Edge.FLOWER2_RETREAT), retreat, 1e-9);
        assertTrue(Double.isInfinite(planner.parkSeconds(null)));
    }

    /** Prints the provisional estimates and junction corners (not assertions). */
    @Test public void printEstimates() {
        RoutePlanner planner = new RoutePlanner(Alliance.RED);
        for (Edge e : Edge.values())
            System.out.printf("%-20s %6.1f in  %4.2f s%n", e.label, planner.lengthInches(e), planner.legSeconds(e));
        for (AutoPlan.Preset p : AutoPlan.Preset.values()) {
            AutoPlan plan = new AutoPlan();
            plan.apply(p);
            System.out.printf("%-48s est %5.1f s%n", p.label, plan.estimateSeconds(planner));
        }
        Node[][] pairs = {{Node.SOUTH, Node.GARDEN_INTAKE}, {Node.NORTH, Node.GARDEN_INTAKE}, {Node.GARDEN_INTAKE, Node.NORTH},
                {Node.GARDEN_INTAKE, Node.SOUTH}, {Node.SOUTH, Node.FLOWER1_INTAKE}, {Node.FLOWER1_INTAKE, Node.NORTH},
                {Node.NORTH, Node.FLOWER2_INTAKE}, {Node.FLOWER2_INTAKE, Node.SOUTH}, {Node.SOUTH, Node.PARK}, {Node.NORTH, Node.PARK}};
        for (Node[] pr : pairs) System.out.println(pr[0] + " -> " + pr[1] + ": " + planner.describe(planner.route(pr[0], pr[1])));
    }
}
