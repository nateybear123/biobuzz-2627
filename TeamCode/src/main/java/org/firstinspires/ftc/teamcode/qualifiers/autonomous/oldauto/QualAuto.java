package org.firstinspires.ftc.teamcode.qualifiers.autonomous.oldauto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.dashboard.PedroDrawing;
import org.firstinspires.ftc.teamcode.dashboard.PoseHistory;
import org.firstinspires.ftc.teamcode.dashboard.SlothboardTelemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;
import org.firstinspires.ftc.teamcode.subsystems.BallIndicator;
import org.firstinspires.ftc.teamcode.turret.AimConfig;
import org.firstinspires.ftc.teamcode.turret.ShotGate;
import org.firstinspires.ftc.teamcode.turret.ShotTable;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;

/**
 * Qualifier autonomous, shared by {@link RedAuto} and {@link BlueAuto}.
 *
 * The routine (an Ivy command sequence) only says where to drive and when to intake or shoot.
 * Every loop, {@link #periodic} does the things that never stop: follower update, turret aim,
 * flywheel speed from the distance to the CELL, the shot gate, and saving the pose for TeleOp.
 *
 * Put the robot exactly on the start pose (AutoPaths.start) before INIT and keep it still while
 * the Pinpoint calibrates. INIT closes the pollen blocker and stows the flower pulley.
 */
public abstract class QualAuto extends NextOpMode {
    private final QualRobot robot;
    private final AutoPaths paths;
    private final Follower follower;
    private final String error;
    private final PoseHistory history = new PoseHistory();
    private final ShotGate gate = new ShotGate();
    private final BallIndicator balls;

    private boolean shooting, forceOpen, flywheelOn, parking;
    private long loops;
    private double startTime = Double.NaN;
    private Command routine;
    private String step = "Waiting for PLAY";

    private static double now() { return System.nanoTime() / 1e9; }

    protected QualAuto(QualRobot robot, boolean blue) {
        super(robot, BulkReadHook.INSTANCE);
        SlothboardTelemetry.install();
        this.robot = robot;
        AimConfig.BLUE_ALLIANCE = blue; // Before initialize: the turret picks this alliance's CELL.
        robot.initialize(hardwareMap);
        balls = new BallIndicator(hardwareMap);
        paths = new AutoPaths(blue);

        Follower created = null;
        String problem = null;
        try {
            created = Constants.create(hardwareMap);
            created.setPose(paths.start);
        } catch (RuntimeException e) {
            problem = "Pedro follower failed: " + e.getMessage();
        }
        follower = created;
        error = problem;

        // Allowed before the match (R103). Blocker closed holds the preloads; pulley up keeps 18 in.
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
    }

    @Override
    public void disabledPeriodic() {
        balls.init(now());
        if (follower != null) {
            follower.localizer.update(); // Localizer only: follower.update() would drive.
            PoseStorage.save(follower.pose());
            PedroDrawing.drawFollower(follower, history);
        }
        robot.turret.initLoop(false); // Holds still; the absolute encoder already zeroed it.
        Telemetry.log("Alliance", AimConfig.BLUE_ALLIANCE ? "BLUE" : "RED");
        Telemetry.log("Start pose (put the robot here)", paths.start);
        Telemetry.log("Turret", robot.turret.status());
        if (error != null) Telemetry.log("Drive", error);
        Telemetry.log("Status", "Ready - press PLAY");
    }

    @Override
    public void start() {
        startTime = now();
        flywheelOn = true;
        routine = buildRoutine();
        routine.schedule();
    }

    private Command buildRoutine() {
        return sequential(
                step("Shoot preloads"),
                drive(paths::shootPreloads),
                shoot(),

                step("Garden intake"),
                robot.intake.turnOn(),
                drive(paths::gardenIntake),
                waitSeconds(() -> AutoConfig.INTAKE_DWELL_S),
                step("Shoot garden balls"),
                drive(paths::shootGardenBalls),
                shoot(),
                robot.intake.turnOff(),

                step("Flower 1 intake"),
                robot.flowerIntakePulley.down(),
                robot.intake.turnOn(),
                drive(paths::flower1Intake),
                waitSeconds(() -> AutoConfig.INTAKE_DWELL_S),
                robot.flowerIntakePulley.up(),
                step("Shoot flower 1 balls"),
                drive(paths::shootFlowerBalls),
                shoot(),
                robot.intake.turnOff(),

                step("Flower 2 intake"),
                robot.flowerIntakePulley.down(),
                robot.intake.turnOn(),
                drive(paths::flower2Intake),
                waitSeconds(() -> AutoConfig.INTAKE_DWELL_S),
                robot.flowerIntakePulley.up(),
                step("Shoot flower 2 balls"),
                drive(paths::shootFlower2Balls),
                shoot(),

                parkSequence()
        );
    }

    /** Everything off, pulley stowed, drive to park. Also used when time runs out. */
    private Command parkSequence() {
        return sequential(
                instant(() -> {
                    parking = true;
                    step = "Park";
                    shooting = false;
                    forceOpen = false;
                    flywheelOn = false;
                    robot.flywheel.stopImmediately();
                }),
                robot.intake.turnOff(),
                robot.flowerIntakePulley.up(),
                drive(() -> paths.park(follower != null ? follower.pose() : paths.start)),
                step("Done")
        );
    }

    // ---------------------------------------------------------------- Building blocks

    private Command step(String name) { return instant(() -> step = name); }

    /** Follow a path. Built when the step starts. Ends at the end of the path or after PATH_TIMEOUT_S. */
    private Command drive(Supplier<Path> path) {
        final long[] startLoop = {0};
        final double[] t0 = {0};
        return new CommandBuilder()
                .setStart(() -> {
                    startLoop[0] = loops;
                    t0[0] = now();
                    if (follower != null) follower.follow(path.get());
                })
                // Wait for one follower.update() so isBusy reflects the new path.
                .setDone(() -> follower == null
                        || (loops > startLoop[0] + 1 && !follower.isBusy())
                        || now() - t0[0] >= AutoConfig.PATH_TIMEOUT_S);
    }

    /**
     * One volley. The robot holds the end of the last path. The blocker opens once the turret is
     * aimed and the flywheel is at speed (or after READY_TIMEOUT_S anyway) and stays open FEED_TIME_S.
     */
    private Command shoot() {
        final double[] t0 = {0};
        final double[] openedAt = {Double.NaN};
        return new CommandBuilder()
                .setStart(() -> {
                    t0[0] = now();
                    openedAt[0] = Double.NaN;
                    shooting = true;
                    forceOpen = false;
                })
                .setExecute(() -> {
                    double now = now();
                    if (gate.isOpen() && Double.isNaN(openedAt[0])) openedAt[0] = now;
                    double waited = now - t0[0];
                    // Aim not settling: shoot once the flywheel is at speed. Never firing at all is worse.
                    if (!gate.isOpen() && waited >= AutoConfig.READY_TIMEOUT_S
                            && (robot.flywheel.isAtSpeed() || waited >= AutoConfig.READY_TIMEOUT_S + AutoConfig.FLYWHEEL_TIMEOUT_S))
                        forceOpen = true;
                })
                .setDone(() -> !Double.isNaN(openedAt[0]) && now() - openedAt[0] >= AutoConfig.FEED_TIME_S)
                .setEnd(condition -> {
                    shooting = false;
                    forceOpen = false;
                });
    }

    private Command waitSeconds(DoubleSupplier seconds) {
        final double[] t0 = {0};
        return new CommandBuilder()
                .setStart(() -> t0[0] = now())
                .setDone(() -> now() - t0[0] >= seconds.getAsDouble());
    }

    // ---------------------------------------------------------------- Every loop

    @Override
    public void periodic() {
        double now = now();
        balls.update(now, follower == null ? Double.NaN : Math.hypot(follower.velocity().vx, follower.velocity().vy));
        Telemetry.log("Ball sensor", balls.status());
        if (!parking && AutoConfig.PARK_BY_S > 0 && now - startTime >= AutoConfig.PARK_BY_S) {
            if (routine != null) routine.cancel();
            routine = parkSequence();
            routine.schedule();
        }

        if (follower != null) {
            follower.update();
            Pose pose = follower.pose();
            PoseStorage.save(pose);
            PedroDrawing.drawFollower(follower, history);
            robot.turret.update(pose.x(), pose.y(), pose.heading(), follower.velocity().omega, 0, false);
        } else {
            robot.turret.update(Double.NaN, Double.NaN, Double.NaN, 0, 0, false);
        }
        loops++;

        if (flywheelOn) {
            double velocity = ShotTable.velocityFor(robot.turret.distanceToGoal(), robot.turret.tracker().audienceSelected());
            robot.flywheel.setTargetVelocity(Double.isFinite(velocity) ? velocity : ShooterConfig.FALLBACK_VELOCITY);
        }
        boolean ready = robot.turret.readyToShoot(robot.flywheel);
        robot.pollenBlocker.setOpen(gate.update(now, shooting, forceOpen, ready));
        robot.intake.setFeeding(gate.isOpen());

        // NextFTC runs the routine's commands and the mechanisms after this.
        Telemetry.log("Step", step);
        Telemetry.log("Time (s)", String.format("%.1f", now - startTime));
        if (error != null) Telemetry.log("Drive", error);
        Telemetry.log("READY TO SHOOT", ready);
        Telemetry.log("Blocker", gate.isOpen() ? (forceOpen ? "OPEN (timed out waiting)" : "OPEN") : shooting ? "closed, waiting for aim/flywheel" : "closed");
        Telemetry.log("Turret aimed / flywheel at speed", robot.turret.aligned() + " / " + robot.flywheel.isAtSpeed());
        Telemetry.log("Intake power", String.format("%.2f", robot.intake.getPower()));
        Telemetry.log("Target CELL", robot.turret.targetName());
        Telemetry.log("Turret", robot.turret.status());
        Telemetry.log("Distance (in)", robot.turret.distanceToGoal());
        Telemetry.log("Aim error (deg)", robot.turret.errorDegrees());
        Telemetry.log("Flywheel target/actual", String.format("%.0f / %.0f",
                robot.flywheel.getGoalVelocity(), robot.flywheel.getCurrentVelocity()));
        if (follower != null) Telemetry.log("Pose", follower.pose());
    }

    @Override
    public void end() {
        balls.off();
        if (routine != null) routine.cancel();
        if (follower != null) {
            PoseStorage.save(follower.pose()); // TeleOp starts from here.
            follower.stop();
        }
        robot.stopAll();
    }
}
