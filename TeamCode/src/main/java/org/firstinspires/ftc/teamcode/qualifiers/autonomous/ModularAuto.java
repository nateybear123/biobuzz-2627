package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.BallSensorConfig;
import org.firstinspires.ftc.teamcode.config.ModularAutoConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.dashboard.PedroDrawing;
import org.firstinspires.ftc.teamcode.dashboard.PoseHistory;
import org.firstinspires.ftc.teamcode.dashboard.SlothboardTelemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.GuardedLocalizer;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;
import org.firstinspires.ftc.teamcode.subsystems.BallIndicator;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Node;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Pickup;
import org.firstinspires.ftc.teamcode.turret.AimConfig;
import org.firstinspires.ftc.teamcode.turret.GoalTracker;

import java.util.ArrayList;
import java.util.List;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

/**
 * One autonomous for both alliances, built in INIT from puzzle pieces (see {@link AutoSelector}):
 *   start -> shoot preloads -> (collect -> shoot at the active CELL)* -> park
 *
 * Before INIT: put the robot on the START pose for the selected alliance (red (56, 9) facing 270,
 * i.e. back to the audience wall; blue is the 180-degree rotation) and keep it still. Pick the
 * routine with gamepad 1 during INIT; it is frozen at PLAY.
 *
 * Every loop {@link #periodic} updates the follower (once), the turret aim, the flywheel and shot
 * gate, and checks the DYNAMIC park deadline; the Ivy routine only decides where to go and when to
 * intake or shoot. Events are logged to the Robot Controller log, tag "ModularAuto".
 *
 * The old fixed routines (oldauto/RedAuto, BlueAuto) are untouched and remain the fallback.
 */
@NextAutonomous(name = "Modular Auto", group = "Qualifiers", preselectTeleop = "Qual TeleOp")
public class ModularAuto extends NextOpMode {
    private final QualRobot robot;
    private final Follower follower;
    private final String error;
    private final AutoSelector selector;
    private final PoseHistory history = new PoseHistory();

    private AutoPlan plan;
    private AutoLog log;
    private AutoNavigator nav;
    private AutoActions actions;
    private Command routine;
    private double startTime = Double.NaN;
    /** Set the moment park is triggered (before the park command itself starts), so it fires once. */
    private boolean parkTriggered;
    private Alliance seededAlliance;
    private final List<String> startProblems = new ArrayList<>();

    private BallIndicator balls;
    /** INIT: times the Pinpoint stopped reporting START and START was written again; when it was last written. */
    private int startReapplied;
    /** GuardedLocalizer.rejectedReads() at PLAY, so the log and telemetry count this run only. */
    private int badReadsAtStart;
    private double startWrittenAt = Double.NEGATIVE_INFINITY;
    private static double now() { return System.nanoTime() / 1e9; }

    public ModularAuto(QualRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        SlothboardTelemetry.install();
        this.robot = robot;
        // Drive-only never carries over from an earlier run: it must be switched on in THIS INIT.
        AutoPlan.current.driveOnly = false;
        selector = new AutoSelector(AutoPlan.current);
        AimConfig.BLUE_ALLIANCE = AutoPlan.current.alliance.blue(); // Before initialize: turret picks this alliance's CELL.
        robot.initialize(hardwareMap);
        balls = new BallIndicator(hardwareMap);
        // Keep autonomous aiming on odometry until camera corrections are proven on the robot.
        robot.turret.setMode(Turret.Mode.ODOMETRY);
        robot.turret.tracker().setCameraSwitching(false); // Never in INIT: the first volley uses the start CELL.

        Follower created = null;
        String problem = null;
        try {
            created = Constants.create(hardwareMap);
        } catch (RuntimeException e) {
            problem = "Pedro follower failed: " + e.getMessage();
        }
        follower = created;
        error = problem;
        seedAlliance(AutoPlan.current.alliance);

        // Allowed before the match (R103). Blocker closed holds the preloads; ramp up keeps 18 in.
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
    }

    /** New alliance: turret targets that alliance's starting CELL and odometry starts at its START. */
    private void seedAlliance(Alliance alliance) {
        seededAlliance = alliance;
        AimConfig.BLUE_ALLIANCE = alliance.blue();
        robot.turret.resetTarget();
        if (follower != null) {
            follower.setPose(Node.START.pose(alliance));
            startWrittenAt = now();
            robot.turret.poseReset();
        }
    }

    // ---------------------------------------------------------------- INIT

    @Override
    public void disabledPeriodic() {
        robot.turret.tracker().setCameraSwitching(false);
        selector.handle(gamepad1);
        AutoPlan selected = selector.plan();
        if (selector.consumeChanged() && selected.alliance != seededAlliance) seedAlliance(selected.alliance);

        RoutePlanner planner = new RoutePlanner(selected.alliance);
        selector.render(planner);

        if (follower != null) {
            follower.localizer.update(); // Localizer only: follower.update() would drive.
            Pose pose = follower.pose();
            PoseStorage.save(pose);
            PedroDrawing.drawFollower(follower, history);
            // Inhibited: reads the Limelight (tip detection) without moving the turret.
            if (!robot.turret.homing()) robot.turret.update(pose.x(), pose.y(), pose.heading(), 0, 0, true);
            Pose start = Node.START.pose(selected.alliance);
            Telemetry.log("Put robot at START", String.format("(%.0f, %.0f) heading %.0f", start.x(), start.y(), Math.toDegrees(start.heading())));
            Telemetry.log("Odometry pose", String.format("(%.1f, %.1f) %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            double off = Math.hypot(pose.x() - start.x(), pose.y() - start.y());
            double turnOff = Math.abs(Math.toDegrees(Math.atan2(Math.sin(pose.heading() - start.heading()),
                    Math.cos(pose.heading() - start.heading()))));
            // The robot sits on START in INIT, so any other reading means the Pinpoint dropped or reset the pose.
            if ((off > 1.0 || turnOff > 2.0) && now() - startWrittenAt > 0.3) {
                follower.setPose(start);
                startWrittenAt = now();
                robot.turret.poseReset();
                startReapplied++;
            }
            if (startReapplied > 0)
                Telemetry.log("WARNING", String.format("Pinpoint lost the START pose, re-applied x%d (last read %.1f in / %.0f deg off): check its cable",
                        startReapplied, off, turnOff));
        } else {
            robot.turret.initLoop(false);
        }
        GoalTracker tracker = robot.turret.tracker();
        Telemetry.log("Start CELL", robot.turret.targetName() + (ModularAutoConfig.CAMERA_SWITCHES_CELL
                ? " (locked for the first volley; after it the camera may switch)"
                : " (camera never switches it; a tip is assumed after each volley)"));
        Telemetry.log("Camera", !robot.turret.cameraAvailable() ? "NO LIMELIGHT: tips cannot be seen, consider PLANNED mode"
                : "selected CELL reads " + tracker.selectedSeen() + ", other " + tracker.otherSeen() + " | " + tracker.lastFrameNote());
        Telemetry.log("Turret", robot.turret.status());
        double turretDeg = robot.turret.angleDegrees();
        Telemetry.log("Turret angle", Double.isFinite(turretDeg)
                ? String.format("%.1f deg (barrel straight forward should read 0 +/- 3)", turretDeg) : "not zeroed");
        if (Double.isFinite(turretDeg) && Math.abs(turretDeg) > 10)
            Telemetry.log("WARNING", "Turret angle is not ~0: point the barrel straight forward and re-INIT");
        boolean turretNotReady = !selected.driveOnly && (!robot.turret.homed() || !TurretConfig.calibrated());
        if (turretNotReady)
            Telemetry.log("WARNING", "Turret not homed/calibrated: it can never report aligned, so NO volley will fire");
        if (GuardedLocalizer.rejectedReads() > 0)
            Telemetry.log("WARNING", "Pinpoint failed " + GuardedLocalizer.rejectedReads() + " reads since the app started: check its cable");
        if (error != null) Telemetry.log("DRIVE ERROR", error);
        boolean planOk = selected.errors().isEmpty();
        Telemetry.log("Status", planOk ? "Ready - press PLAY" : "FIX ERRORS (will run preloads + park)");
        // Lights: red = initialization failed, yellow = turret not calibrated, blue fade (as in TeleOp INIT) = ready for PLAY.
        boolean failed = error != null || !planOk;
        if (failed) balls.init(now(), BallSensorConfig.INIT_FAILED_POSITION);
        else if (turretNotReady) balls.init(now(), BallSensorConfig.INIT_TURRET_POSITION);
        else balls.init(now());
        Telemetry.log("Lights", failed ? "RED: initialization failed" : turretNotReady ? "YELLOW: turret not calibrated" : "BLUE: ready");
    }

    // ---------------------------------------------------------------- PLAY

    @Override
    public void start() {
        startTime = now();
        badReadsAtStart = GuardedLocalizer.rejectedReads();
        plan = selector.plan().copy(); // Frozen: INIT changes no longer apply.
        log = new AutoLog(() -> now() - startTime, 8);
        if (plan.alliance != seededAlliance) seedAlliance(plan.alliance);
        if (!plan.errors().isEmpty()) {
            startProblems.addAll(plan.errors());
            for (String e : plan.errors()) log.event("PLAN", "INVALID, running preloads + park: " + e);
            plan.pickups.clear();
            plan.shootPreloads = true;
        }
        if (follower == null) {
            startProblems.add("No follower: robot will not move");
            log.event("ABORT", "No Pedro follower: " + error);
            return;
        }
        RoutePlanner planner = new RoutePlanner(plan.alliance);
        final AutoActions[] holder = new AutoActions[1];
        nav = new AutoNavigator(follower, planner, () -> holder[0].rampDown(),
                intake -> holder[0].raiseRampWhenClear(intake), () -> holder[0].lowerRampWhileDriving(), log);
        actions = new AutoActions(robot, nav, plan, () -> now() - startTime, log);
        holder[0] = actions;
        actions.startMatch();
        routine = buildRoutine();
        routine.schedule();
    }

    private Command buildRoutine() {
        List<Command> steps = new ArrayList<>();
        if (plan.startDelayS > 0) {
            steps.add(actions.setModule(String.format("Start delay %.1fs", plan.startDelayS)));
            steps.add(AutoActions.waitSeconds(() -> plan.startDelayS));
        }
        steps.add(actions.setModule("Drive to SOUTH"));
        steps.add(nav.goTo(Node.SOUTH));
        if (plan.shootPreloads) steps.add(actions.shoot("preloads", plan.preloadShootAt.node));
        for (int i = 0; i < plan.pickups.size(); i++) {
            Pickup p = plan.pickups.get(i);
            steps.add(actions.collect(p));
            steps.add(actions.shoot(p.label, plan.shootAt[i].node));
        }
        steps.add(plan.park ? actions.park("routine finished") : actions.finishWithoutPark());
        return sequential(steps.toArray(new Command[0]));
    }

    // ---------------------------------------------------------------- Every loop

    @Override
    public void periodic() {
        double elapsed = now() - startTime;
        robot.turret.tracker().setCameraSwitching(actions != null && actions.cameraMaySwitchCell());
        balls.update(now(), follower == null ? Double.NaN : Math.hypot(follower.velocity().vx, follower.velocity().vy));
        Telemetry.log("Ball sensor", balls.status());
        if (follower == null) {
            robot.turret.update(Double.NaN, Double.NaN, Double.NaN, 0, 0, false);
            Telemetry.log("DRIVE ERROR", error);
            return;
        }

        // DYNAMIC park deadline: from where the robot will be when its current leg ends, park
        // must still fit with PARK_BUFFER_S to spare. HARD_PARK_BY_S is only a backstop.
        double parkDeadline = actions.parkDeadline();
        if (plan.park && !parkTriggered && !actions.parking() && !nav.lost()) {
            String why = null;
            if (elapsed >= parkDeadline)
                why = String.format("DYNAMIC deadline %.1fs reached (park needs %.1fs + %.1fs buffer)",
                        parkDeadline, actions.parkNeedSeconds(), ModularAutoConfig.PARK_BUFFER_S);
            else if (ModularAutoConfig.HARD_PARK_BY_S > 0 && elapsed >= ModularAutoConfig.HARD_PARK_BY_S)
                why = String.format("backstop HARD_PARK_BY_S %.1fs reached", ModularAutoConfig.HARD_PARK_BY_S);
            if (why != null) {
                parkTriggered = true;
                routine.cancel();
                log.event("ABORT", "Stopping " + actions.module() + ": " + why);
                routine = sequential(nav.finishInFlight(), actions.park(why));
                routine.schedule();
            }
        }

        nav.update(); // The only follower.update() in this OpMode.
        Pose pose = follower.pose();
        PoseStorage.save(pose);
        PedroDrawing.drawFollower(follower, history);
        // Drive-only: the turret holds still (still reads the Limelight for CELL/tip telemetry).
        robot.turret.update(pose.x(), pose.y(), pose.heading(), follower.velocity().omega, 0, !actions.live());
        actions.periodic();
        // NextFTC runs the mechanisms and the routine's commands after this.
        telemetry(elapsed, pose, parkDeadline);
    }

    private void telemetry(double elapsed, Pose pose, double parkDeadline) {
        if (!actions.live()) Telemetry.log("!!! DRIVE-ONLY TEST !!!", "shooter, intake, ramp OFF; volleys/pickups simulated");
        Telemetry.log("Time", String.format("%.1fs elapsed, %.1fs left", elapsed, actions.remaining()));
        int badReads = GuardedLocalizer.rejectedReads() - badReadsAtStart;
        if (badReads > 0) Telemetry.log("WARNING", "Pinpoint failed " + badReads + " reads this run (kept the last pose): check its cable");
        Telemetry.log("Module", actions.module() + "  |  " + actions.detail());
        for (String p : startProblems) Telemetry.log("PLAN ERROR (ran preloads + park)", p);

        Node at = nav.lastNode();
        Telemetry.log("Nav: confirmed / target", (nav.lost() ? "LOST (" + nav.lostReason() + ")" : String.valueOf(at))
                + " -> " + nav.target());
        String leg = nav.activeLeg();
        Telemetry.log("Nav: leg (actual / est)", leg == null ? "stopped" : leg);
        Telemetry.log("Nav: last leg", nav.lastLegResult());
        Telemetry.log("Pose", String.format("(%.1f, %.1f) %.0f deg, %.0f in/s", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()), nav.speedInS()));
        double need = actions.parkNeedSeconds();
        Telemetry.log("Park", actions.parking() || parkTriggered ? "PARKING" : !plan.park ? "off"
                : Double.isInfinite(need) ? "cannot park (LOST)"
                : String.format("needs %.1fs; must start by %.1fs (%.1fs margin)", need, parkDeadline, parkDeadline - elapsed));

        Telemetry.log("POLLEN (ESTIMATE, no sensors)", actions.pollen().held() + " held, ~" + actions.pollen().launched() + " launched");
        Telemetry.log("Active CELL", robot.turret.targetName() + " -> shoot from " + actions.shootingNodeForActiveCell()
                + (plan.cellMode == AutoPlan.CellMode.PLANNED ? " (PLANNED mode)" : ""));
        Telemetry.log("CELL confidence", actions.cellSummary());
        Telemetry.log("Tip detection", actions.tipSuspected() ? "TIP SUSPECTED (feeding paused)" : "no tip seen");
        Telemetry.log("Shot", actions.shotState() + " | blocker " + (actions.gateOpen() ? "OPEN" : "closed"));
        Telemetry.log("Turret", String.format("angle %.1f deg, aligned %s, error %.1f deg, power %.2f, %s",
                robot.turret.angleDegrees(), robot.turret.aligned(), robot.turret.errorDegrees(),
                robot.turret.motorPower(), robot.turret.status()));
        Telemetry.log("Flywheel", String.format("at speed %s, %.0f / %.0f", robot.flywheel.isAtSpeed(),
                robot.flywheel.getCurrentVelocity(), robot.flywheel.getGoalVelocity()));
        Telemetry.log("Ramp", robot.flowerIntakePulley.status());
        Telemetry.log("Last skip/abort", log.lastSkip());
        for (String line : log.recent()) Telemetry.log("log", line);
    }

    /**
     * STOP (or the 30 s end). Every step runs even if an earlier one throws: cancel the routine,
     * zero the drive motors, stop intake/flywheel/turret. Servos keep their last position.
     */
    @Override
    public void end() {
        balls.off();
        try {
            if (routine != null) routine.cancel();
        } catch (RuntimeException ignored) { }
        if (follower != null) {
            try {
                PoseStorage.save(follower.pose()); // TeleOp starts from here.
                follower.stop();
            } catch (RuntimeException ignored) { }
            try {
                follower.drivetrain.stop(); // follower.stop() only clears its state; this zeroes the motors.
            } catch (RuntimeException ignored) { }
        }
        try {
            robot.stopAll();
        } catch (RuntimeException ignored) { }
        if (log != null) log.event("PLAN", String.format("OpMode ended at %.1fs, %d failed Pinpoint reads hidden", now() - startTime,
                GuardedLocalizer.rejectedReads() - badReadsAtStart));
    }
}
