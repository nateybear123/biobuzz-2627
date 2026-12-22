package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.ModularAutoConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Node;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Pickup;
import org.firstinspires.ftc.teamcode.turret.GoalTracker;
import org.firstinspires.ftc.teamcode.turret.LastBallBoost;
import org.firstinspires.ftc.teamcode.turret.ShotGate;
import org.firstinspires.ftc.teamcode.turret.ShotRegression;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;

/**
 * The puzzle pieces: shoot at the active CELL, collect a pickup, park. Each piece decides what to
 * do when it STARTS (lazy), from the real match clock, the confirmed node and the CELL the turret's
 * tracker currently believes is raised. Nothing sleeps: every wait is a command that finishes on a
 * condition or timeout while the loop keeps updating the follower and turret.
 *
 * Shooting rule: the blocker only opens while ALL of these hold, and it never opens on a timeout:
 *   measured pose on the shooting node in front of the ACTIVE CELL, robot settled, turret aligned,
 *   flywheel at speed (to start), no tip in progress.
 * If they are not met within READY_TIMEOUT_S, the volley is abandoned and the POLLEN stay inside.
 *
 * DRIVE-ONLY mode (plan.driveOnly): the flywheel, intake, blocker and flower ramp never move; the
 * turret holds still. Volleys and pickups are simulated with the same timing so complete routines,
 * time checks and parking can be tested safely.
 *
 * POLLEN counting is an estimate: see {@link PollenEstimate}.
 */
public final class AutoActions {
    private final QualRobot robot;
    private final AutoNavigator nav;
    private final AutoPlan plan;
    private final DoubleSupplier elapsed;
    private final AutoLog log;
    private final ShotGate gate = new ShotGate();
    private final LastBallBoost lastBallBoost = new LastBallBoost();
    private final PollenEstimate pollen = new PollenEstimate();
    private final boolean live;

    private boolean shooting, flywheelOn, parking;
    private int plannedTipsUsed, lastSwitchCount;
    private boolean lastVolleyTipped;
    /**
     * A volley has started feeding: if it pauses (turret knocked off by a shot) the blocker reopens
     * as soon as the turret is aimed again, without waiting for the flywheel to recover from the
     * shot's dip (it is not required again once feeding, same as the volley's own check).
     */
    private boolean volleyFeeding;
    /**
     * Tip check pending since a volley that launched POLLEN (VISION mode): the turret keeps the
     * camera on the CELL while driving; {@link #resolveTipCheck} decides after the next pickup.
     */
    private boolean tipCheckPending, cellAtVolley;
    private double volleyEndedAt = Double.NaN;
    private int launchedAtVolley;
    private String volleyLabel = "";
    private String module = "Waiting for PLAY", detail = "-";
    private String shotState = "-";

    /** @param elapsed seconds since PLAY */
    public AutoActions(QualRobot robot, AutoNavigator nav, AutoPlan plan, DoubleSupplier elapsed, AutoLog log) {
        this.robot = robot;
        this.nav = nav;
        this.plan = plan;
        this.elapsed = elapsed;
        this.log = log;
        this.live = !plan.driveOnly;
    }

    private static double now() { return System.nanoTime() / 1e9; }

    public double remaining() { return AutoPlan.AUTO_SECONDS - elapsed.getAsDouble(); }
    public PollenEstimate pollen() { return pollen; }
    public boolean parking() { return parking; }
    public boolean live() { return live; }
    public String module() { return module; }
    public String detail() { return detail; }
    public String shotState() { return shotState; }
    public boolean gateOpen() { return gate.isOpen(); }
    private boolean aborted() { return nav.lost() || parking; }

    private Command module(String name) {
        return instant(() -> {
            module = name;
            detail = "-";
        });
    }

    // ---------------------------------------------------------------- Every loop

    /**
     * A step that does nothing and finishes at once. Never use Ivy's Command.NOOP for this: it
     * never finishes, so a sequence containing it stalls forever (seen on the robot 2026-12-15).
     */
    static Command skip() { return com.pedropathing.ivy.commands.Commands.instant(() -> { }); }

    /** Flywheel speed, shot gate and feeding. Call once per loop after the turret update. */
    public void periodic() {
        updateRampRaise();
        if (!live) {
            robot.pollenBlocker.setOpen(false);
            robot.intake.setFeeding(false);
        } else {
            // AUTO has its own fit and boost (ModularAutoConfig), so tuning AUTO never changes TeleOp.
            double boost = lastBallBoost.update(now(), gate.isOpen(),
                    ModularAutoConfig.AUTO_LAST_BALL_BOOST, ModularAutoConfig.AUTO_LAST_BALL_BOOST_AFTER_S,
                    ModularAutoConfig.AUTO_FIRST_BALL_OFFSET);
            if (flywheelOn) {
                double velocity = ShotRegression.predict(ModularAutoConfig.AUTO_SLOPE, ModularAutoConfig.AUTO_INTERCEPT,
                        ShooterConfig.REGRESSION_MIN_DISTANCE, ShooterConfig.REGRESSION_MAX_DISTANCE,
                        robot.turret.distanceToGoal());
                robot.flywheel.setTargetVelocity(Math.max(0,
                        (Double.isFinite(velocity) ? velocity : ShooterConfig.FALLBACK_VELOCITY) + boost + autoOffset()));
            }
            boolean ready = volleyFeeding ? robot.turret.aligned() : robot.turret.readyToShoot(robot.flywheel);
            robot.pollenBlocker.setOpen(gate.update(now(), shooting, false, ready));
            robot.intake.setFeeding(gate.isOpen());
        }
        // Tip detection log (vision may switch the target at any time, not only during volleys).
        int switches = robot.turret.tracker().autoSwitches();
        if (switches != lastSwitchCount) {
            lastSwitchCount = switches;
            log.event("CELL", "Camera saw the HIVE tip; target now " + robot.turret.targetName()
                    + " -> shoot from " + shootingNodeForActiveCell());
        }
    }

    /** AUTO-only flywheel adjustment: overall plus the shooting node the robot is at. */
    private double autoOffset() {
        Node at = nav.lastNode();
        return ModularAutoConfig.AUTO_FLYWHEEL_OFFSET
                + (at == Node.SOUTH ? ModularAutoConfig.SOUTH_FLYWHEEL_OFFSET
                : at == Node.NORTH ? ModularAutoConfig.NORTH_FLYWHEEL_OFFSET : 0)
                + (robot.turret.tracker().audienceSelected() ? 0 : ModularAutoConfig.FAR_CELL_FLYWHEEL_OFFSET);
    }

    public void startMatch() {
        flywheelOn = live;
        lastSwitchCount = robot.turret.tracker().autoSwitches();
        log.event("PLAN", plan.alliance + (live ? "" : " DRIVE-ONLY") + ": " + plan.sequenceText()
                + ", CELL mode " + plan.cellMode + (ModularAutoConfig.CAMERA_SWITCHES_CELL
                        ? " (camera CELL switching after the first volley)" : " (camera CELL switching OFF)")
                + ", start delay " + plan.startDelayS + "s");
    }

    // ---------------------------------------------------------------- Mechanism pieces

    /** When the ramp was last commanded down (NaN = up). Tracked in DRIVE-ONLY mode too, for timing. */
    private double rampDownAt = Double.NaN;

    /** Flower intake point the ramp is waiting to be clear of before it rises; null = nothing pending. */
    private Node raiseWhenClearOf;

    /**
     * After backing out of a flower: raise the ramp once the robot is RAMP_UP_CLEARANCE_IN from
     * {@code intake} (checked every loop in {@link #periodic}). Never waits; the robot keeps driving.
     */
    public Command raiseRampWhenClear(Node intake) {
        return instant(() -> {
            if (!Double.isNaN(rampDownAt)) raiseWhenClearOf = intake;
        });
    }

    private void updateRampRaise() {
        if (raiseWhenClearOf == null) return;
        if (nav.lost()) return; // Position unknown: never lift blind; it may still be under the flower.
        double away = nav.distance(raiseWhenClearOf);
        if (away < ModularAutoConfig.RAMP_UP_CLEARANCE_IN) return;
        if (live) robot.flowerIntakePulley.setDown(false);
        rampDownAt = Double.NaN;
        log.event("RAMP", String.format("Up: %.1f in clear of %s", away, raiseWhenClearOf));
        raiseWhenClearOf = null;
    }

    /** The flower intake point nearest the robot (to stay clear of when raising during park). */
    private Node nearestFlowerIntake() {
        Node best = null;
        for (Pickup p : Pickup.values()) {
            if (p.needsRamp && (best == null || nav.distance(p.intake) < nav.distance(best))) best = p.intake;
        }
        return best;
    }

    /** Start lowering the ramp without waiting (at the start of the drive to a flower). */
    public Command lowerRampWhileDriving() {
        return instant(() -> {
            raiseWhenClearOf = null; // Heading to a flower again: keep it down.
            if (!Double.isNaN(rampDownAt)) return; // Already down.
            if (live) robot.flowerIntakePulley.setDown(true);
            rampDownAt = now();
        });
    }

    /** Ramp down, then wait until it has had RAMP_DOWN_S to get there (less if it started earlier). */
    public Command rampDown() {
        return lazy(() -> {
            raiseWhenClearOf = null;
            if (Double.isNaN(rampDownAt)) {
                if (live) robot.flowerIntakePulley.setDown(true);
                rampDownAt = now();
            }
            final double remaining = Math.max(0, ModularAutoConfig.RAMP_DOWN_S - (now() - rampDownAt));
            return waitSeconds(() -> remaining);
        });
    }


    private Command intakeOn() { return live ? robot.intake.turnOn() : skip(); }
    private Command intakeOff() { return live ? robot.intake.turnOff() : skip(); }

    public static Command waitSeconds(DoubleSupplier seconds) {
        final double[] t0 = {0};
        return new CommandBuilder()
                .setStart(() -> t0[0] = now())
                .setDone(() -> now() - t0[0] >= seconds.getAsDouble());
    }

    // ---------------------------------------------------------------- CELL

    /** The shooting node in front of the CELL the tracker currently says is raised. */
    public Node shootingNodeForActiveCell() {
        boolean audience = robot.turret.tracker().audienceSelected();
        return Node.SOUTH.facesAudienceCell(plan.alliance) == audience ? Node.SOUTH : Node.NORTH;
    }

    /** One line about the active CELL and how much the camera backs it up. */
    public String cellSummary() {
        GoalTracker t = robot.turret.tracker();
        if (!robot.turret.cameraAvailable()) return "no Limelight: assumed (start CELL" + (plan.cellMode == AutoPlan.CellMode.PLANNED ? " + PLANNED tips)" : ")");
        String seen = t.selectedSeen() == null ? "not in view" : t.selectedSeen() + " (" + t.selectedTags() + " tags)";
        return String.format("seen %s, other %s, fused %s, auto switches %d", seen,
                t.otherSeen() == null ? "not in view" : t.otherSeen(), t.locked(now()) ? "yes" : "no", t.autoSwitches());
    }

    public boolean tipSuspected() { return robot.turret.tracker().tipSuspected(now()); }

    /** True once a volley has launched POLLEN: before that nothing of ours can have tipped the HIVE. */
    private boolean launchedAny;

    /** Whether the camera may switch the CELL now (see ModularAutoConfig.CAMERA_SWITCHES_CELL). */
    public boolean cameraMaySwitchCell() { return ModularAutoConfig.CAMERA_SWITCHES_CELL && launchedAny; }

    // ---------------------------------------------------------------- Shooting

    /**
     * Shoot everything held at the active CELL. If a tip interrupts the volley and POLLEN remain,
     * re-check the CELL, drive to the other front-facing node and shoot again (at most
     * MAX_REPOSITIONS times, and only if there is time left to still park).
     */
    public Command shootAtActiveCell(String label) { return shoot(label, null); }

    /** Fixed shooting node for the volley in progress; null = in front of the raised CELL (AUTO). */
    private Node fixedShootNode;

    /**
     * Shoot what is held. {@code at} null = AUTO: go to the node in front of the raised CELL, and
     * move again if the HIVE tips. A fixed node: shoot from there whichever CELL is raised (the
     * turret aims at it); after a tip it re-shoots from the same node. Shooting the far CELL from
     * SOUTH (or the audience CELL from NORTH) lobs over the other CELL and can drop into it.
     */
    public Command shoot(String label, Node at) {
        final int attempts = 1 + Math.max(0, ModularAutoConfig.MAX_REPOSITIONS);
        Command[] tries = new Command[attempts];
        for (int i = 0; i < attempts; i++) {
            final int attempt = i;
            tries[i] = lazy(() -> {
                fixedShootNode = at;
                // Nothing to shoot: leave the check for the next pickup (the HIVE may still be tipping).
                if (attempt == 0 && pollen.held() > 0) resolveTipCheck("before volley " + label);
                return volleyAttempt(label, attempt);
            });
        }
        return sequential(module("Shoot " + label + (at == null ? "" : " at " + at)), sequential(tries),
                instant(() -> fixedShootNode = null), intakeOff());
    }

    /** Where this volley shoots from: the fixed node, or in front of the raised CELL. */
    private Node shootNode() { return fixedShootNode != null ? fixedShootNode : shootingNodeForActiveCell(); }

    private Command volleyAttempt(String label, int attempt) {
        if (aborted()) return skip();
        if (pollen.held() <= 0) {
            if (attempt == 0) log.event("SKIP", "Shoot " + label + ": no POLLEN held (estimate)");
            return skip();
        }
        if (attempt > 0 && !lastVolleyTipped) return skip();
        Node target = shootNode();
        // Only a SHORT volley has to fit: if time runs out mid-volley the park deadline stops it
        // and parks, so some POLLEN still score instead of none.
        double need = nav.secondsTo(target) + ModularAutoConfig.MIN_VOLLEY_S
                + (plan.park ? nav.planner().parkSeconds(target) : 0) + ModularAutoConfig.PARK_BUFFER_S;
        if (remaining() < need) {
            log.event("SKIP", String.format("Shoot %s at %s: needs %.1fs incl. park, %.1fs left; keeping ~%d",
                    label, target, need, remaining(), pollen.held()));
            return skip();
        }
        return sequential(
                instant(() -> detail = (attempt == 0 ? "to " : "re-shoot after tip, to ") + target),
                nav.goTo(target),
                volley(target, label));
    }

    /** Why the robot is not ready to shoot from {@code node}, or null if it is. */
    private String notReadyReason(Node node, boolean needFlywheel) {
        if (shootNode() != node) return "active CELL is now in front of " + shootingNodeForActiveCell();
        if (!nav.physicallyAt(node, ModularAutoConfig.SHOOT_POS_TOL_IN, ModularAutoConfig.SHOOT_HEADING_TOL_DEG))
            return String.format("not on %s (%.1f in, %.0f deg)", node, nav.distance(node), nav.headingErrorDeg(node));
        if (!nav.settled()) return String.format("still moving (%.1f in/s)", nav.speedInS());
        if (!live) return null;
        if (!robot.turret.aligned()) return String.format("turret not aligned (angle %.1f, error %.1f deg, %s)", robot.turret.angleDegrees(), robot.turret.errorDegrees(), robot.turret.status());
        if (needFlywheel && !(robot.flywheel.getGoalVelocity() > 0 && robot.flywheel.isAtSpeed()))
            return String.format("flywheel %.0f / %.0f", robot.flywheel.getCurrentVelocity(), robot.flywheel.getGoalVelocity());
        return null;
    }

    /**
     * One volley at {@code node}. Feeds only while every condition holds; pauses on brief loss of
     * aim/position or a suspected tip; ends if the tracker switches CELL; abandons (keeps POLLEN)
     * if never ready within READY_TIMEOUT_S. Launched POLLEN are estimated from blocker-open time.
     */
    private Command volley(Node node, String label) {
        final double[] t0 = {0}, last = {0}, openTime = {0}, badSince = {Double.NaN}, simFeedStart = {Double.NaN};
        final boolean[] feeding = {false}, tipped = {false}, skip = {false}, abandoned = {false}, started = {false};
        final boolean[] startCell = {false};
        final int[] switchesAtStart = {0};
        final String[] reason = {null};
        return new CommandBuilder()
                .setStart(() -> {
                    started[0] = true;
                    GoalTracker tracker = robot.turret.tracker();
                    t0[0] = last[0] = now();
                    openTime[0] = 0;
                    badSince[0] = simFeedStart[0] = Double.NaN;
                    feeding[0] = tipped[0] = abandoned[0] = false;
                    reason[0] = null;
                    startCell[0] = tracker.audienceSelected();
                    switchesAtStart[0] = tracker.autoSwitches();
                    lastVolleyTipped = false;
                    boolean cellMoved = shootNode() != node;
                    skip[0] = !nav.at(node) || cellMoved;
                    if (skip[0]) {
                        // CELL changed while driving: let the next attempt go to the other node.
                        lastVolleyTipped = cellMoved && !nav.lost();
                        log.event("SKIP", "Volley " + label + " at " + node + (cellMoved ? ": HIVE tipped on the way" : ": did not arrive"));
                    }
                })
                .setExecute(() -> {
                    if (skip[0]) return;
                    double now = now();
                    if (gate.isOpen()) openTime[0] += now - last[0];
                    last[0] = now;
                    if (robot.turret.tracker().audienceSelected() != startCell[0]) {
                        tipped[0] = true;
                        shooting = false;
                        shotState = "HIVE tipped: stopped feeding";
                        return;
                    }
                    boolean tipHold = ModularAutoConfig.TIP_GUARD && tipSuspected();
                    if (!feeding[0]) {
                        String why = tipHold ? "tip suspected" : notReadyReason(node, true);
                        shotState = why == null ? "READY" : "waiting: " + why;
                        if (why == null) {
                            feeding[0] = true;
                            volleyFeeding = true;
                            if (!live) simFeedStart[0] = now;
                        } else if (now - t0[0] >= ModularAutoConfig.READY_TIMEOUT_S) {
                            abandoned[0] = true;
                            reason[0] = why;
                        }
                    } else {
                        // Flywheel dips after each launch, so it is not required again once feeding.
                        String why = tipHold ? "tip suspected" : notReadyReason(node, false);
                        if (why == null) badSince[0] = Double.NaN;
                        else if (Double.isNaN(badSince[0])) badSince[0] = now;
                        boolean pause = tipHold || (why != null && now - badSince[0] >= ModularAutoConfig.MISALIGN_PAUSE_S);
                        shooting = live && !pause;
                        shotState = pause ? "PAUSED: " + why : "FEEDING";
                        if (pause && now - badSince[0] >= ModularAutoConfig.READY_TIMEOUT_S) {
                            abandoned[0] = true;
                            reason[0] = "paused too long: " + why;
                        }
                    }
                })
                .setDone(() -> skip[0] || tipped[0] || abandoned[0] || aborted()
                        || (live && openTime[0] >= pollen.feedSecondsNeeded(AutoConfig.FEED_TIME_S))
                        || (!live && feeding[0] && now() - simFeedStart[0] >= pollen.feedSecondsNeeded(AutoConfig.FEED_TIME_S))
                        || now() - t0[0] >= ModularAutoConfig.VOLLEY_TIMEOUT_S)
                .setEnd(condition -> {
                    shooting = false;
                    volleyFeeding = false;
                    // Ivy also ends steps of a cancelled sequence that never started: nothing to report.
                    if (!started[0] || skip[0]) return;
                    started[0] = false;
                    int fired;
                    if (live) fired = pollen.onFeed(openTime[0], AutoConfig.FEED_TIME_S);
                    else fired = feeding[0] && !tipped[0] && !abandoned[0] ? pollen.simulateFeedAll() : 0;
                    if (fired > 0 && !launchedAny) {
                        launchedAny = true;
                        if (ModularAutoConfig.CAMERA_SWITCHES_CELL) log.event("CELL", "First volley launched: the camera may switch the CELL from now on");
                    }
                    lastVolleyTipped = tipped[0] && pollen.held() > 0;
                    // A tip already seen during the volley needs no check; otherwise watch while driving.
                    if (live && !tipped[0] && fired > 0 && plan.cellMode == AutoPlan.CellMode.VISION
                            && robot.turret.cameraAvailable()) {
                        tipCheckPending = true;
                        cellAtVolley = robot.turret.tracker().audienceSelected();
                        volleyEndedAt = now();
                        launchedAtVolley = fired;
                        volleyLabel = label;
                    }
                    double took = now() - t0[0];
                    String end = tipped[0] ? "HIVE tipped" : abandoned[0] ? "ABANDONED (" + reason[0] + ")"
                            : condition == EndCondition.INTERRUPTED ? "stopped (STOP or park)"
                            : aborted() ? "aborted for park" : took >= ModularAutoConfig.VOLLEY_TIMEOUT_S ? "volley timeout" : "complete";
                    log.event(abandoned[0] ? "ABORT" : "SHOT", String.format("Volley %s @%s: ~%d launched%s, %.1fs (est %.1fs), %s; ~%d still held",
                            label, node, fired, live ? "" : " (simulated)", took, ModularAutoConfig.VOLLEY_ESTIMATE_S, end, pollen.held()));
                    shotState = "-";
                    if (plan.cellMode == AutoPlan.CellMode.PLANNED) applyPlannedTips(switchesAtStart[0]);
                });
    }

    /**
     * Decide whether the HIVE tipped after the last volley. Runs after the next pickup (and before
     * any volley), while the turret has kept the camera on the CELL the whole drive:
     *  - the camera saw the tip -> the tracker already switched; nothing to do;
     *  - the CELL was seen still RAISED at least TIP_SETTLE_S after the volley -> no tip, keep it;
     *  - neither -> assume it tipped (scoring into the raised CELL tips it) and aim at the other.
     */
    public void resolveTipCheck(String when) {
        if (!tipCheckPending) return;
        tipCheckPending = false;
        GoalTracker tracker = robot.turret.tracker();
        double since = now() - volleyEndedAt;
        if (tracker.audienceSelected() != cellAtVolley) {
            log.event("CELL", String.format("Tip after volley %s was SEEN while driving; target %s (%s)",
                    volleyLabel, robot.turret.targetName(), when));
        } else if (ModularAutoConfig.TRUST_RAISED_READING
                && tracker.selectedRaisedAt() >= volleyEndedAt + ModularAutoConfig.TIP_SETTLE_S
                && !(tracker.selectedLoweredAt() > tracker.selectedRaisedAt())) {
            log.event("CELL", String.format("No tip after volley %s: CELL seen RAISED %.1fs after it; keeping %s (%s)",
                    volleyLabel, tracker.selectedRaisedAt() - volleyEndedAt, robot.turret.targetName(), when));
        } else if (ModularAutoConfig.ASSUME_TIP_AFTER_VOLLEY) {
            tracker.assumeTip(now(), volleyEndedAt + ModularAutoConfig.TIP_SETTLE_S);
            log.event("CELL", String.format("Tip ASSUMED after volley %s (~%d launched, not seen in %.1fs); target now %s (%s)",
                    volleyLabel, launchedAtVolley, since, robot.turret.targetName(), when));
        }
    }

    /**
     * PLANNED mode: when the cumulative POLLEN launched passes the next configured threshold,
     * assume the HIVE tipped and point the tracker at the other CELL, unless the camera already saw a tip.
     */
    private void applyPlannedTips(int switchesAtStart) {
        GoalTracker tracker = robot.turret.tracker();
        int visionSwitches = tracker.autoSwitches() - switchesAtStart;
        int toggles = 0;
        while (pollen.launched() >= ModularAutoConfig.plannedTip(plannedTipsUsed)) {
            plannedTipsUsed++;
            toggles++;
        }
        toggles -= visionSwitches; // The camera already did these.
        if (toggles > 0 && toggles % 2 == 1) {
            tracker.select(!tracker.audienceSelected(), now());
            log.event("CELL", "PLANNED: assuming HIVE tipped after ~" + pollen.launched() + " launched; target "
                    + robot.turret.targetName());
        }
    }

    // ---------------------------------------------------------------- Collecting

    /**
     * Drive to the pickup (joined with the intake leg where smooth), collect, and for flowers back
     * out and raise the ramp. Skipped (with the reason logged) if POLLEN may still be inside, or if
     * collecting, shooting and parking would not fit in the time left.
     */
    public Command collect(Pickup p) {
        return lazy(() -> {
            if (aborted()) return skip();
            if (!pollen.pickupAllowed()) {
                log.event("SKIP", "Collect " + p.label + ": ~" + pollen.held() + " POLLEN may still be inside (capacity 4)");
                return skip();
            }
            double need = cycleSeconds(p);
            if (remaining() < need) {
                // No time to shoot it, but maybe to grab it and park loaded for TeleOp.
                double grab = collectThenParkSeconds(p);
                if (ModularAutoConfig.COLLECT_FOR_TELEOP && remaining() >= grab) {
                    log.event("PLAN", String.format("Collect %s for TELEOP: shooting too (%.1fs) does not fit, "
                            + "collect + park (%.1fs) does; %.1fs left", p.label, need, grab, remaining()));
                } else {
                    log.event("SKIP", String.format("Collect %s: cycle + park needs %.1fs (collect + park %.1fs), %.1fs left",
                            p.label, need, grab, remaining()));
                    return skip();
                }
            }
            List<Command> steps = new ArrayList<>();
            steps.add(module("Collect " + p.label));
            steps.add(intakeOn());
            steps.add(nav.goTo(p.intake));
            steps.add(waitSeconds(() -> AutoConfig.INTAKE_DWELL_S));
            steps.add(instant(() -> {
                // No ball sensors: reaching the pickup is assumed to fill the robot.
                if (nav.at(p.intake)) {
                    pollen.onPickup();
                    log.event("PICK", p.label + ": assumed 4 collected" + (live ? "" : " (simulated)"));
                    resolveTipCheck("after " + p.label + " pickup");
                } else {
                    log.event("ABORT", p.label + " intake not reached (at " + nav.lastNode() + ")");
                }
            }));
            // Flowers: back out and raise the ramp now. The garden retreat joins the next drive.
            if (p.needsRamp) steps.add(nav.goTo(p.approach));
            return sequential(steps.toArray(new Command[0]));
        });
    }

    /** Collect, then park straight from the pickup (holding it for TeleOp) + buffer. */
    public double collectThenParkSeconds(Pickup p) {
        RoutePlanner planner = nav.planner();
        return nav.secondsTo(p.intake) + AutoConfig.INTAKE_DWELL_S
                + (plan.park ? planner.parkSeconds(p.intake) : 0) + ModularAutoConfig.PARK_BUFFER_S;
    }

    /** Collect + shoot (worst shooting node) + park afterwards + buffer, from the confirmed node. */
    public double cycleSeconds(Pickup p) {
        RoutePlanner planner = nav.planner();
        double collect = nav.secondsTo(p.intake) + AutoConfig.INTAKE_DWELL_S;
        // Shooting node: the one picked in the menu, else the one in front of the CELL raised NOW.
        // (Was: always the slower of SOUTH/NORTH, which skipped the last pickup far too early. If the
        // HIVE tips later, the dynamic park deadline in ModularAuto still parks in time.)
        int slot = plan.pickups.indexOf(p);
        Node fixed = slot >= 0 && slot < plan.shootAt.length ? plan.shootAt[slot].node : null;
        Node shootAt = fixed != null ? fixed : shootingNodeForActiveCell();
        double after = planner.routeSeconds(p.intake, shootAt) + (plan.park ? planner.parkSeconds(shootAt) : 0);
        return collect + after + ModularAutoConfig.VOLLEY_ESTIMATE_S + ModularAutoConfig.PARK_BUFFER_S;
    }

    // ---------------------------------------------------------------- Parking and stopping

    /**
     * Seconds needed to park from right now: finish the leg being driven (if any), then the
     * authored route to PARK from where that leg ends (including any flower retreat and ramp).
     * Infinite if the robot is LOST (it cannot park safely).
     */
    public double parkNeedSeconds() {
        if (nav.lost()) return Double.POSITIVE_INFINITY;
        return nav.remainingLegSeconds() + nav.planner().parkSeconds(nav.nodeAfterActiveLeg());
    }

    /** Latest match time (s) at which parking can start and still finish with PARK_BUFFER_S to spare. */
    public double parkDeadline() {
        return AutoPlan.AUTO_SECONDS - parkNeedSeconds() - ModularAutoConfig.PARK_BUFFER_S;
    }

    /** Everything off, ramp up (after backing out of a flower), drive to PARK. */
    public Command park(String why) {
        return sequential(
                instant(() -> {
                    parking = true;
                    module = "Park";
                    detail = why;
                    stopShooter();
                    log.event("PARK", why + String.format(" (est %.1fs to park, %.1fs left)", parkNeedSeconds(), remaining()));
                }),
                intakeOff(),
                lazy(() -> {
                    if (nav.lost()) {
                        log.event("ABORT", "Not parking: position unknown (" + nav.lostReason() + ")");
                        return nav.holdHere();
                    }
                    // Ramp down: it rises once the robot is clear of the nearest flower (at once if it
                    // already is), never while still under it. The route to PARK backs out first.
                    Command ramp = Double.isNaN(rampDownAt) ? (live ? robot.flowerIntakePulley.up() : skip())
                            : raiseRampWhenClear(nearestFlowerIntake());
                    return sequential(ramp, nav.goTo(Node.PARK));
                }),
                instant(() -> {
                    detail = nav.at(Node.PARK) ? "Parked" : "Park NOT reached (" + nav.lastNode() + ")";
                    log.event("PARK", detail + String.format(" at %.1fs", elapsed.getAsDouble()));
                }));
    }

    /** End of routine without parking: everything off, hold position. */
    public Command finishWithoutPark() {
        return sequential(instant(() -> {
            module = "Done (park off)";
            stopShooter();
        }), intakeOff(), nav.holdHere());
    }

    private void stopShooter() {
        shooting = false;
        flywheelOn = false;
        if (live) robot.flywheel.stopImmediately();
    }

    public Command setModule(String text) { return module(text); }
}
