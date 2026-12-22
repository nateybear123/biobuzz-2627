package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.ModularAutoConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Edge;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Kind;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Node;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import java.util.function.Supplier;

/**
 * Drives the robot between nodes using ONLY the authored paths.
 *
 * Position rules (safety first):
 *  - A node is CONFIRMED only when the measured pose is within ARRIVE_TOL of it.
 *  - Ending a leg a little off (within CORRECT_MAX_IN / CORRECT_MAX_DEG of the node it was going to)
 *    triggers a short straight correction (Pedro hold on that node's pose). Never at an intake node,
 *    which sits against a wall or a flower.
 *  - An intake leg that stops short because the robot pushed into POLLEN/flower counts as done if
 *    the robot is still ON the intake path: the retreat is the same path reversed, so starting it
 *    from there is a known-safe connection.
 *  - A leg starts only if the robot is at its start node, or on that leg's own path near its start
 *    (Pedro then continues from the closest point).
 *  - Anything else: LOST. The robot holds where it is and no further path is ever started. It never
 *    adopts some other nearby node and runs a path drawn from a different position.
 *
 * Call {@link #update} exactly once per loop: it is the only place follower.update() runs.
 */
public final class AutoNavigator {
    /** Robot within this distance (in) of a path counts as on it. */
    static final double ON_PATH_TOL_IN = 2.5;
    /** Corrections never rotate more than this (a 17.5 in square near a wall cannot turn far). */
    static final double CORRECT_MAX_DEG = 10.0;
    /**
     * The first leg (START -> SOUTH) drives away from the audience wall into open space, so it may
     * begin this far (in) / START_TOL_DEG off the START pose: the follower merges onto the path.
     */
    static final double START_TOL_IN = 3.0, START_TOL_DEG = 5.0;

    private final Follower follower;
    private final RoutePlanner planner;
    private final Supplier<Command> rampDown, lowerRampWhileDriving;
    /** Given the flower's intake node: raise the ramp once the robot is clear of it. */
    private final Function<Node, Command> raiseRampWhenClear;
    private final AutoLog log;

    private Node lastNode = Node.START;
    private Node target;
    private String lostReason;
    private long loops;
    private Leg inFlight;
    private String lastLegResult = "-";

    /** {@code lowerRampWhileDriving}: starts the ramp down without waiting; null = never early. */
    public AutoNavigator(Follower follower, RoutePlanner planner, Supplier<Command> rampDown,
                         Function<Node, Command> raiseRampWhenClear, Supplier<Command> lowerRampWhileDriving, AutoLog log) {
        this.follower = follower;
        this.planner = planner;
        this.rampDown = rampDown;
        this.raiseRampWhenClear = raiseRampWhenClear;
        this.lowerRampWhileDriving = lowerRampWhileDriving;
        this.log = log;
    }

    private static double now() { return System.nanoTime() / 1e9; }

    public void update() {
        follower.update();
        loops++;
    }

    public RoutePlanner planner() { return planner; }
    public Node lastNode() { return lastNode; }
    public Node target() { return target; }
    public boolean at(Node node) { return lastNode == node; }
    public boolean lost() { return lastNode == null; }
    public String lostReason() { return lostReason; }
    public String lastLegResult() { return lastLegResult; }
    public Pose pose() { return follower.pose(); }

    /** Label, elapsed and estimate of the leg being driven, or null. */
    public String activeLeg() {
        Leg leg = inFlight;
        return leg == null ? null : String.format("%s  %.1fs / est %.1fs (%s)", leg.label, now() - leg.t0, leg.estimate, leg.phase);
    }

    /** Node the robot is driving to right now (end of the active leg), or null when stopped. */
    public Node inFlightTo() { Leg leg = inFlight; return leg == null ? null : leg.to; }

    /**
     * Seconds left on the active leg: a correction still to finish, then the remaining path length
     * at planning speed (0 when stopped).
     */
    public double remainingLegSeconds() {
        Leg leg = inFlight;
        if (leg == null) return 0;
        switch (leg.phase) {
            case PRE_CORRECT:  // Correction, then the whole leg.
                return ModularAutoConfig.CORRECT_TIMEOUT_S + leg.estimate;
            case POST_CORRECT:
                return ModularAutoConfig.CORRECT_TIMEOUT_S;
            case FOLLOW: {
                double remaining = follower.isBusy() ? follower.remainingDistance() : 0;
                if (!Double.isFinite(remaining)) remaining = 0;
                return remaining / Math.max(1, ModularAutoConfig.AVG_SPEED_IN_S) + ModularAutoConfig.LEG_OVERHEAD_S;
            }
            default:
                return 0;
        }
    }

    /** Where the robot will be once the active leg ends (or where it is). */
    public Node nodeAfterActiveLeg() { Node to = inFlightTo(); return to != null ? to : lastNode; }

    public double speedInS() { return Math.hypot(follower.velocity().vx, follower.velocity().vy); }
    public double turnDegS() { return Math.toDegrees(Math.abs(follower.velocity().omega)); }

    /** Robot has stopped moving: measured speed, not just "path finished". */
    public boolean settled() {
        return speedInS() <= ModularAutoConfig.SETTLE_SPEED_IN_S && turnDegS() <= ModularAutoConfig.SETTLE_TURN_DEG_S;
    }

    /** Measured pose within tolerances of a node (used to gate shooting on the ACTUAL position). */
    public boolean physicallyAt(Node node, double tolIn, double tolDeg) {
        return distance(node) <= tolIn && headingErrorDeg(node) <= tolDeg;
    }

    public double distance(Node node) {
        Pose p = follower.pose(), n = node.pose(planner.alliance());
        return Math.hypot(p.x() - n.x(), p.y() - n.y());
    }

    public double headingErrorDeg(Node node) {
        return Math.toDegrees(Math.abs(Angle.normalizeSigned(follower.pose().heading() - node.pose(planner.alliance()).heading())));
    }

    /** Estimated seconds to drive from the last confirmed node to {@code goal}. */
    public double secondsTo(Node goal) { return planner.routeSeconds(lastNode, goal); }

    // ---------------------------------------------------------------- Commands

    /**
     * A step that does nothing and finishes at once. Never use Ivy's Command.NOOP for this: it
     * never finishes, so a sequence containing it stalls forever (seen on the robot 2026-12-15).
     */
    static Command skip() { return com.pedropathing.ivy.commands.Commands.instant(() -> { }); }

    /**
     * Drive to {@code goal}. The route is planned when the command STARTS from the node the robot
     * is actually at by then. Finishes with {@link #at}(goal) true on success; check it.
     */
    public Command goTo(Node goal) {
        return lazy(() -> build(goal));
    }

    private Command build(Node goal) {
        target = goal;
        if (lost()) return skip();
        List<Edge> route = planner.route(lastNode, goal);
        if (route == null) {
            log.event("ABORT", "No authored route " + lastNode + " -> " + goal);
            return skip();
        }
        if (route.isEmpty()) return skip();
        log.event("NAV", lastNode + " -> " + goal + ": " + planner.describe(route)
                + String.format(" (est %.1fs)", planner.routeSeconds(route)));
        List<Command> steps = new ArrayList<>();
        List<List<Edge>> chains = planner.chains(route);
        for (int i = 0; i < chains.size(); i++) {
            List<Edge> chain = chains.get(i);
            Edge first = chain.get(0), last = chain.get(chain.size() - 1);
            // The drive that ends at a flower's approach point: start lowering the ramp now, so the
            // rampDown below finds it already down and does not wait.
            if (ModularAutoConfig.RAMP_DOWN_WHILE_DRIVING && lowerRampWhileDriving != null && i + 1 < chains.size()) {
                Edge next = chains.get(i + 1).get(0);
                if (next.kind == Kind.INTAKE && RoutePlanner.pickupOf(next).needsRamp) steps.add(lowerRampWhileDriving.get());
            }
            // Always: makes sure the ramp is down and has had RAMP_DOWN_S (waits only what is left).
            if (first.kind == Kind.INTAKE && RoutePlanner.pickupOf(first).needsRamp) steps.add(rampDown.get());
            steps.add(new Leg(chain).command(false));
            // Backing out of a flower: arm the raise BEFORE the retreat starts. It happens only once the
            // measured pose is RAMP_UP_CLEARANCE_IN from the intake point, so never under the flower.
            if (first.kind == Kind.RETREAT && RoutePlanner.pickupOf(first).needsRamp) {
                steps.add(raiseRampWhenClear.apply(RoutePlanner.pickupOf(first).intake));
            }
        }
        return sequential(steps.toArray(new Command[0]));
    }

    /**
     * Park was triggered while a leg was being driven: let the robot finish that leg (it only ever
     * runs authored paths), then confirm where it is. Never cuts across the field.
     */
    public Command finishInFlight() {
        return lazy(() -> inFlight == null ? skip() : inFlight.command(true));
    }

    /** Stop where the robot is. */
    public Command holdHere() {
        return instant(() -> follower.hold(follower.pose()));
    }

    // ---------------------------------------------------------------- One leg

    private enum Phase { PRE_CORRECT, FOLLOW, POST_CORRECT, DONE }

    /** One chain of edges followed as a single Pedro path, with arrival checks and corrections. */
    private final class Leg {
        final List<Edge> chain;
        final Node from, to;
        final String label;
        final double estimate;
        final boolean endsAtIntake;
        Path path;
        Phase phase = Phase.DONE;
        double t0, phaseStart, stoppedSince = Double.NaN;
        /** When the robot first reached the intake line of this leg (NaN = not yet). */
        double intakeSince = Double.NaN;
        long startLoop;

        Leg(List<Edge> chain) {
            this.chain = chain;
            from = chain.get(0).from;
            to = chain.get(chain.size() - 1).to;
            endsAtIntake = chain.get(chain.size() - 1).kind == Kind.INTAKE;
            label = describe(chain);
            estimate = planner.routeSeconds(chain);
            path = buildPath(chain);
        }

        Command command(boolean resume) {
            return new CommandBuilder()
                    .setStart(() -> {
                        if (resume) { startLoop = loops; return; } // Keep the phase it was in.
                        t0 = now();
                        phase = Phase.DONE;
                        if (lost()) return;
                        if (lastNode != from) {
                            log.event("ABORT", label + ": robot is at " + lastNode + ", not " + from);
                            return;
                        }
                        inFlight = this;
                        if (physicallyAt(from, ModularAutoConfig.ARRIVE_TOL_IN, ModularAutoConfig.ARRIVE_TOL_DEG)
                                || (from == Node.START && physicallyAt(from, START_TOL_IN, START_TOL_DEG))
                                || onPathNearStart()) {
                            startFollowing();
                        } else if (chain.get(0).kind == Kind.RETREAT
                                && (inEscapeZone(from) || nearLine(chain.get(0).path(planner.alliance())))) {
                            // Twisted/shoved while picking up: back straight out from where it really is.
                            log.event("NAV", String.format("Escape: %.1f in / %.0f deg off %s, straight back to %s",
                                    distance(from), headingErrorDeg(from), from, chain.get(0).to));
                            path = escapePath(chain);
                            startFollowing();
                        } else if (correctable(from)) {
                            log.event("NAV", String.format("Correcting %.1f in onto %s before %s", distance(from), from, label));
                            follower.hold(from.pose(planner.alliance()));
                            setPhase(Phase.PRE_CORRECT);
                        } else {
                            fail(String.format("%.1f in / %.0f deg from %s before %s", distance(from), headingErrorDeg(from), from, label));
                        }
                    })
                    .setExecute(this::step)
                    .setDone(() -> phase == Phase.DONE)
                    .setEnd(condition -> {
                        // Cancelled (park triggered): keep driving this authored path; finishInFlight resumes it.
                        if (condition != EndCondition.NATURALLY) return;
                        if (inFlight == this) inFlight = null;
                    });
        }

        private void step() {
            double now = now();
            switch (phase) {
                case PRE_CORRECT:
                    if (physicallyAt(from, ModularAutoConfig.ARRIVE_TOL_IN, ModularAutoConfig.ARRIVE_TOL_DEG)) startFollowing();
                    else if (now - phaseStart > ModularAutoConfig.CORRECT_TIMEOUT_S) fail("correction onto " + from + " timed out");
                    break;
                case FOLLOW: {
                    boolean finished = loops > startLoop + 1 && !follower.isBusy();
                    if (endsAtIntake && Double.isNaN(intakeSince) && onLastEdge()) intakeSince = now;
                    double intaking = Double.isNaN(intakeSince) ? 0 : now - intakeSince;
                    // Intake drives end on their own short clock (no 4 s wait pushing into a flower).
                    boolean intakeDone = endsAtIntake && !Double.isNaN(intakeSince)
                            && intaking >= planner.legSeconds(lastEdge()) + ModularAutoConfig.INTAKE_EXTRA_S;
                    boolean timedOut = intakeDone || now - t0 >= Math.max(ModularAutoConfig.LEG_TIMEOUT_MIN_S, 2 * estimate);
                    if (finished || timedOut) { arrive(timedOut); break; }
                    // Intake leg pressed against the wall/flower at the END of the line: done early. Stopped
                    // further out it keeps pushing (collecting) until the intake clock above runs out.
                    boolean stalled = endsAtIntake && intaking >= 0.5 && speedInS() < ModularAutoConfig.SETTLE_SPEED_IN_S
                            && distance(to) <= ModularAutoConfig.INTAKE_STALL_MAX_IN && (onLastEdge() || inEscapeZone(to));
                    if (!stalled) stoppedSince = Double.NaN;
                    else if (Double.isNaN(stoppedSince)) stoppedSince = now;
                    else if (now - stoppedSince >= ModularAutoConfig.INTAKE_STALL_S) {
                        follower.hold(follower.pose()); // Stop pushing.
                        confirm(String.format("stopped against the intake %.1f in from %s", distance(to), to));
                    }
                    break;
                }
                case POST_CORRECT:
                    if (physicallyAt(to, ModularAutoConfig.ARRIVE_TOL_IN, ModularAutoConfig.ARRIVE_TOL_DEG)) confirm("corrected");
                    else if (now - phaseStart > ModularAutoConfig.CORRECT_TIMEOUT_S) fail("correction onto " + to + " timed out");
                    break;
                default:
                    break;
            }
        }

        private void startFollowing() {
            stoppedSince = Double.NaN;
            intakeSince = Double.NaN;
            follower.follow(path);
            startLoop = loops;
            setPhase(Phase.FOLLOW);
        }

        private void arrive(boolean timedOut) {
            if (timedOut) follower.hold(follower.pose());
            String why = timedOut ? "TIMED OUT" : "ended";
            if (physicallyAt(to, ModularAutoConfig.ARRIVE_TOL_IN, ModularAutoConfig.ARRIVE_TOL_DEG)) {
                confirm(why);
            } else if (endsAtIntake && onLastEdge()) {
                // Stopped short in the POLLEN/flower but still on the intake line: retreat is safe from here.
                confirm(String.format("%s %.1f in short of %s, on the intake path", why, distance(to), to));
            } else if (endsAtIntake && (inEscapeZone(to) || (timedOut && !Double.isNaN(intakeSince) && onLastEdgeLoose()))) {
                // Twisted/shoved off the line by the flower: the retreat escapes from here.
                confirm(String.format("%s %.1f in / %.0f deg off %s (pushed off the line)", why, distance(to), headingErrorDeg(to), to));
            } else if (!endsAtIntake && correctable(to)) {
                log.event("NAV", String.format("%s %s %.1f in / %.0f deg off; correcting", label, why, distance(to), headingErrorDeg(to)));
                follower.hold(to.pose(planner.alliance()));
                setPhase(Phase.POST_CORRECT);
            } else {
                fail(String.format("%s %s %.1f in / %.0f deg from %s", label, why, distance(to), headingErrorDeg(to), to));
            }
        }

        private void confirm(String how) {
            lastNode = to;
            double took = now() - t0;
            lastLegResult = String.format("%s: %.2fs (est %.2fs, %+.2f) %s", label, took, estimate, took - estimate, how);
            log.event("LEG", lastLegResult);
            setPhase(Phase.DONE);
        }

        private void fail(String reason) {
            setPhase(Phase.DONE);
            setLost(reason);
        }

        private void setPhase(Phase p) {
            phase = p;
            phaseStart = now();
        }

        /** Robot is on this leg's path in its first quarter, heading matching: Pedro continues from there. */
        private boolean onPathNearStart() {
            return onPath(path, 0.0, 0.25);
        }

        private Edge lastEdge() { return chain.get(chain.size() - 1); }

        /** Robot is on the final (intake) edge of this leg. */
        private boolean onLastEdge() {
            return onPath(lastEdge().path(planner.alliance()), 0.0, 1.0);
        }

        private boolean onLastEdgeLoose() { return nearLine(lastEdge().path(planner.alliance())); }
    }

    // ---------------------------------------------------------------- Internals

    /**
     * Along an intake/retreat line, twisted or shoved by the flower is fine: within half of
     * RETREAT_ESCAPE_MAX_IN sideways and RETREAT_ESCAPE_MAX_DEG of its heading.
     */
    private boolean nearLine(Path p) {
        Pose r = follower.pose();
        double t = p.curve.closestParameter(Vector2D.cartesian(r.x(), r.y()));
        if (!(t >= 0 && t <= 1)) return false;
        Pose c = p.get(t);
        return Math.hypot(c.x() - r.x(), c.y() - r.y()) <= ModularAutoConfig.RETREAT_ESCAPE_MAX_IN / 2
                && Math.toDegrees(Math.abs(Angle.normalizeSigned(c.heading() - r.heading()))) <= ModularAutoConfig.RETREAT_ESCAPE_MAX_DEG;
    }

    /** Close enough to a pickup's intake point to back straight out of it. */
    private boolean inEscapeZone(Node intake) {
        return AutoLocations.Pickup.atIntake(intake) != null
                && distance(intake) <= ModularAutoConfig.RETREAT_ESCAPE_MAX_IN
                && headingErrorDeg(intake) <= ModularAutoConfig.RETREAT_ESCAPE_MAX_DEG;
    }

    /**
     * Straight line from the measured pose to the retreat's end (the approach point), turning back
     * to the approach heading on the way, then the rest of the chain as authored.
     */
    private Path escapePath(List<Edge> chain) {
        Pose p = follower.pose();
        Pose end = chain.get(0).to.pose(planner.alliance());
        final double start = p.heading();
        final double turn = Angle.normalizeSigned(end.heading() - start);
        Path line = Paths.line(new Pose(p.x(), p.y(), start), new Pose(end.x(), end.y(), end.heading()))
                .heading((curve, t) -> Angle.normalize(start + turn * curve.pathCompletion(t)));
        if (chain.size() == 1) return line;
        Path[] parts = new Path[chain.size()];
        parts[0] = line;
        for (int i = 1; i < parts.length; i++) parts[i] = edgePath(chain.get(i));
        return Paths.path(parts);
    }

    private boolean correctable(Node node) {
        return node != Node.START && AutoLocations.Pickup.atIntake(node) == null
                && distance(node) <= ModularAutoConfig.CORRECT_MAX_IN && headingErrorDeg(node) <= CORRECT_MAX_DEG;
    }

    private boolean onPath(Path path, double minT, double maxT) {
        Pose p = follower.pose();
        double t = path.curve.closestParameter(Vector2D.cartesian(p.x(), p.y()));
        if (!(t >= minT && t <= maxT)) return false;
        Pose c = path.get(Math.max(0, Math.min(1, t)));
        double off = Math.hypot(c.x() - p.x(), c.y() - p.y());
        double headingOff = Math.toDegrees(Math.abs(Angle.normalizeSigned(c.heading() - p.heading())));
        return off <= ON_PATH_TOL_IN && headingOff <= ModularAutoConfig.ARRIVE_TOL_DEG;
    }

    private Path buildPath(List<Edge> chain) {
        if (chain.size() == 1) return edgePath(chain.get(0));
        Path[] parts = new Path[chain.size()];
        for (int i = 0; i < parts.length; i++) parts[i] = edgePath(chain.get(i));
        return Paths.path(parts);
    }

    /**
     * The edge's path, with per-leg limits Pedro applies only while following it: driving INTO a
     * flower or the garden is capped at FLOWER/GARDEN_INTAKE_SPEED_IN_S (maxVelocityConstraint is in in/s; maxPathSpeed
     * is a fraction, do not use it for this), and drives ending at a flower's approach point brake
     * at FLOWER_APPROACH_BRAKING of full braking.
     */
    private Path edgePath(Edge e) {
        Path path = e.path(planner.alliance());
        double cap = RoutePlanner.intakeSpeedCap(e);
        if (!Double.isNaN(cap)) return path.with(Constants.foresightConfig.maxVelocityConstraint.at(cap));
        // Short hops (e.g. NORTH -> Flower 2, 8 in) skip it: there it kept the leg from ever finishing.
        if (RoutePlanner.gentleIntoFlowerApproach(e) && planner.lengthInches(e) >= ModularAutoConfig.FLOWER_APPROACH_BRAKING_MIN_IN) {
            double braking = ModularAutoConfig.FLOWER_APPROACH_BRAKING;
            if (braking > 0 && braking < 1) {
                return path.with(Constants.foresightConfig.maxDecelerationScale.at(braking));
            }
        }
        return path;
    }

    private void setLost(String reason) {
        lastNode = null;
        lostReason = reason;
        inFlight = null;
        log.event("ABORT", "LOST, holding position, no further driving: " + reason);
        follower.hold(follower.pose());
    }

    private static String describe(List<Edge> chain) {
        StringBuilder sb = new StringBuilder();
        for (Edge e : chain) {
            if (sb.length() > 0) sb.append(" + ");
            sb.append(e.label);
        }
        return sb.toString();
    }
}
