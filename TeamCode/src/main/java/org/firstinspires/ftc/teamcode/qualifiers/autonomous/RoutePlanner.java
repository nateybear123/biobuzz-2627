package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.config.ModularAutoConfig;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Edge;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Kind;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Node;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Pickup;

import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

/**
 * Pure route logic (no hardware): which authored edges get from one node to another, which
 * consecutive edges can be followed as one continuous Pedro path, and how long a route should take.
 *
 * Rules:
 *  - Only authored edges are used. Nothing invents a straight line across the field.
 *  - Transit planning uses TRANSIT edges (plus PARK edges when the target is PARK). Intake and
 *    retreat edges are only used to enter/leave a pickup's intake node, never as shortcuts.
 *  - Leaving an intake node always starts with that pickup's retreat.
 */
public final class RoutePlanner {
    private final Alliance alliance;

    public RoutePlanner(Alliance alliance) { this.alliance = alliance; }

    public Alliance alliance() { return alliance; }

    /** Edges from {@code from} to {@code to}; empty if already there; null if there is no legal route. */
    public List<Edge> route(Node from, Node to) {
        if (from == null || to == null) return null;
        if (from == to) return new ArrayList<>();
        if (from == Node.PARK) return null; // Park is the end of AUTO.
        List<Edge> result = new ArrayList<>();
        Pickup leaving = Pickup.atIntake(from);
        if (leaving != null) {
            result.add(leaving.retreatEdge());
            from = leaving.approach;
        }
        Pickup entering = Pickup.atIntake(to);
        Node transitTarget = entering != null ? entering.approach : to;
        List<Edge> transit = shortestTransit(from, transitTarget);
        if (transit == null) return null;
        result.addAll(transit);
        if (entering != null) result.add(entering.intakeEdge());
        return result;
    }

    /** Dijkstra over TRANSIT edges (and PARK edges into PARK), weighted by estimated time. */
    private List<Edge> shortestTransit(Node from, Node to) {
        if (from == to) return new ArrayList<>();
        Map<Node, Double> cost = new EnumMap<>(Node.class);
        Map<Node, Edge> via = new EnumMap<>(Node.class);
        List<Node> open = new ArrayList<>();
        cost.put(from, 0.0);
        open.add(from);
        while (!open.isEmpty()) {
            Node best = open.get(0);
            for (Node n : open) if (cost.get(n) < cost.get(best)) best = n;
            open.remove(best);
            if (best == to) break;
            if (best == Node.PARK) continue;
            for (Edge e : Edge.values()) {
                if (e.from != best) continue;
                boolean usable = e.kind == Kind.TRANSIT || (e.kind == Kind.PARK && e.to == to);
                if (!usable || e.to == Node.START) continue;
                double c = cost.get(best) + legSeconds(e);
                Double old = cost.get(e.to);
                if (old == null || c < old) {
                    cost.put(e.to, c);
                    via.put(e.to, e);
                    if (!open.contains(e.to)) open.add(e.to);
                }
            }
        }
        if (!via.containsKey(to)) return null;
        List<Edge> path = new ArrayList<>();
        for (Node n = to; n != from; n = via.get(n).from) path.add(via.get(n));
        Collections.reverse(path);
        return path;
    }

    // ---------------------------------------------------------------- Chaining

    /**
     * Splits a route into groups that are each followed as one Pedro path. A new group starts at a
     * corner sharper than CHAIN_MAX_CORNER_DEG, a heading mismatch, or a flower-ramp change.
     */
    public List<List<Edge>> chains(List<Edge> route) {
        List<List<Edge>> groups = new ArrayList<>();
        List<Edge> current = null;
        for (Edge e : route) {
            if (current == null || !chainable(current.get(current.size() - 1), e)) {
                current = new ArrayList<>();
                groups.add(current);
            }
            current.add(e);
        }
        return groups;
    }

    public boolean chainable(Edge a, Edge b) {
        if (a.to != b.from) return false;
        if (needsRampChangeBetween(a, b)) return false;
        Path pa = a.path(alliance), pb = b.path(alliance);
        double headingGap = Math.abs(Angle.normalizeSigned(pa.endPose().heading() - pb.get(0).heading()));
        if (Math.toDegrees(headingGap) > 1.0) return false;
        return cornerDegrees(a, b) <= ModularAutoConfig.CHAIN_MAX_CORNER_DEG;
    }

    /**
     * True if the robot must stop between these legs for the flower ramp: before a flower intake
     * (ramp down, line up). Raising after a retreat needs no stop: it happens while driving, once
     * the robot is clear of the flower (AutoActions.raiseRampWhenClear).
     */
    public static boolean needsRampChangeBetween(Edge a, Edge b) {
        return b.kind == Kind.INTAKE && pickupOf(b).needsRamp;
    }

    static Pickup pickupOf(Edge e) {
        for (Pickup p : Pickup.values()) if (p.intakeEdge() == e || p.retreatEdge() == e) return p;
        return null;
    }

    /** Change in travel direction where edge a ends and edge b starts, degrees (0 = straight on). */
    public double cornerDegrees(Edge a, Edge b) {
        Vector2D out = a.path(alliance).curve.tangent(1.0);
        Vector2D in = b.path(alliance).curve.tangent(0.0);
        double turn = Angle.normalizeSigned(in.theta() - out.theta());
        return Math.toDegrees(Math.abs(turn));
    }

    // ---------------------------------------------------------------- Time estimates

    public double lengthInches(Edge e) { return e.path(alliance).curve.length(); }

    /** One leg followed on its own. */
    public double legSeconds(Edge e) {
        return driveSeconds(e) + ModularAutoConfig.LEG_OVERHEAD_S;
    }

    /**
     * Speed cap (in/s) for driving INTO a pickup so the robot does not ram it: FLOWER_INTAKE_SPEED_IN_S
     * for Flower 1, FLOWER2_INTAKE_SPEED_IN_S for Flower 2, GARDEN_INTAKE_SPEED_IN_S for the garden. NaN for every other edge (no cap).
     */
    public static double intakeSpeedCap(Edge e) {
        Pickup p = pickupOf(e);
        if (e.kind != Kind.INTAKE || p == null) return Double.NaN;
        double cap = p == Pickup.FLOWER2 ? ModularAutoConfig.FLOWER2_INTAKE_SPEED_IN_S
                : p.needsRamp ? ModularAutoConfig.FLOWER_INTAKE_SPEED_IN_S : ModularAutoConfig.GARDEN_INTAKE_SPEED_IN_S;
        return Double.isFinite(cap) && cap > 0 ? Math.max(1, cap) : Double.NaN;
    }

    /** A drive (not the retreat) that ends at a flower's approach point: brake gently into it. */
    public static boolean gentleIntoFlowerApproach(Edge e) {
        if (e.kind != Kind.TRANSIT) return false;
        for (Pickup p : Pickup.values()) if (p.needsRamp && p.approach == e.to) return true;
        return false;
    }

    private double driveSeconds(Edge e) {
        double speed = Math.max(1, ModularAutoConfig.AVG_SPEED_IN_S);
        double cap = intakeSpeedCap(e);
        if (!Double.isNaN(cap)) speed = Math.min(speed, cap);
        return lengthInches(e) / speed;
    }

    /**
     * A whole route: driving time, one overhead per separately followed group, and the flower
     * ramp wait the navigator may insert before a flower intake (raising needs no wait).
     */
    public double routeSeconds(List<Edge> route) {
        if (route == null) return Double.POSITIVE_INFINITY;
        double drive = 0, ramp = 0;
        for (Edge e : route) {
            drive += driveSeconds(e);
            Pickup p = pickupOf(e);
            if (p != null && p.needsRamp) {
                if (e.kind == Kind.INTAKE) ramp += ModularAutoConfig.RAMP_DOWN_S;
            }
        }
        return drive + chains(route).size() * ModularAutoConfig.LEG_OVERHEAD_S + ramp;
    }

    public double routeSeconds(Node from, Node to) { return routeSeconds(route(from, to)); }

    /** Estimated time to park from {@code node} (infinite if no route). */
    public double parkSeconds(Node node) { return routeSeconds(node, Node.PARK); }

    /** Human readable route, e.g. "South To Garden + Garden Intake | Garden Retreat". */
    public String describe(List<Edge> route) {
        if (route == null) return "NO ROUTE";
        if (route.isEmpty()) return "(already there)";
        StringBuilder sb = new StringBuilder();
        for (List<Edge> group : chains(route)) {
            if (sb.length() > 0) sb.append(" | ");
            for (int i = 0; i < group.size(); i++) {
                if (i > 0) sb.append(" + ");
                sb.append(group.get(i).label);
            }
        }
        return sb.toString();
    }
}
