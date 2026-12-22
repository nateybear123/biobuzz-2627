package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.BallSensorConfig;
import org.firstinspires.ftc.teamcode.dashboard.PedroDrawing;
import org.firstinspires.ftc.teamcode.dashboard.PoseHistory;
import org.firstinspires.ftc.teamcode.dashboard.SlothboardTelemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths.LeavePaths;
import org.firstinspires.ftc.teamcode.subsystems.BallIndicator;
import org.firstinspires.ftc.teamcode.turret.AimConfig;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;

/**
 * Backup autonomous for matches where the Modular Auto is not run, shared by {@link LeaveAuto}
 * (waits 25 s first, out of the partner's way) and {@link newLeaveAuto} (drives at PLAY): sit still
 * on the start pose for the start delay, then one straight drive from the far wall to the park
 * zone ({@link LeavePaths}), nothing else. No shooting, no intake; the turret holds still.
 *
 * Before INIT: put the robot on the start pose shown in telemetry (red (31.75, 132.66) facing 270;
 * blue is the 180-degree rotation) and keep it still. Pick the alliance in INIT with gamepad 1
 * D-pad left (RED) / right (BLUE); it starts as the alliance last used in Modular Auto.
 *
 * The drawn end point is inside the wall for a 17.5 in robot, so the drive ends when the path ends,
 * when the robot has stopped against the wall for STALL_S, or after TIMEOUT_S; the robot then holds
 * where it is (it does not keep pushing).
 */
public abstract class LeaveAutoBase extends NextOpMode {
    /** Wait this long after PLAY before driving, s. The drive must still fit in the 30 s of AUTO. */
    private final double startDelayS;
    /** The drive gives up this long after it starts, s (the path takes about 1.3 s). */
    private static final double TIMEOUT_S = 4.0;
    /** Slower than STALL_SPEED_IN_S for STALL_S, once MIN_DRIVE_S into the drive = stopped against the wall. */
    private static final double STALL_SPEED_IN_S = 3.0, STALL_S = 0.4, MIN_DRIVE_S = 0.5;

    private final QualRobot robot;
    private final Follower follower;
    private final String error;
    private final BallIndicator balls;
    private final PoseHistory history = new PoseHistory();

    private Alliance alliance = AutoPlan.current.alliance;
    private boolean lastSelect;
    /** INIT: times the Pinpoint stopped reporting the start pose and it was written again; when it was last written. */
    private int startReapplied;
    private double startWrittenAt = Double.NEGATIVE_INFINITY;

    private double startTime = Double.NaN, driveStart = Double.NaN, slowSince = Double.NaN;
    private long driveLoops;
    private boolean waiting, driving;
    private String result = "Waiting for PLAY";

    private static double now() { return System.nanoTime() / 1e9; }

    protected LeaveAutoBase(QualRobot robot, double startDelayS) {
        super(robot, BulkReadHook.INSTANCE);
        this.startDelayS = startDelayS;
        SlothboardTelemetry.install();
        this.robot = robot;
        AimConfig.BLUE_ALLIANCE = alliance.blue(); // Before initialize: the turret picks this alliance's CELL.
        robot.initialize(hardwareMap);
        balls = new BallIndicator(hardwareMap);

        Follower created = null;
        String problem = null;
        try {
            created = Constants.create(hardwareMap);
        } catch (RuntimeException e) {
            problem = "Pedro follower failed: " + e.getMessage();
        }
        follower = created;
        error = problem;
        seedAlliance(alliance);

        // Allowed before the match (R103). Blocker closed holds the preloads; ramp up keeps 18 in.
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
    }

    /** New alliance: TeleOp's turret target and the odometry start pose follow it. */
    private void seedAlliance(Alliance selected) {
        alliance = selected;
        AutoPlan.current.alliance = selected; // Modular Auto and this OpMode share the choice.
        AimConfig.BLUE_ALLIANCE = selected.blue();
        robot.turret.resetTarget();
        if (follower != null) {
            follower.setPose(LeavePaths.start(selected));
            startWrittenAt = now();
            robot.turret.poseReset();
        }
    }

    // ---------------------------------------------------------------- INIT

    @Override
    public void disabledPeriodic() {
        boolean select = gamepad1.dpad_left || gamepad1.dpad_right;
        if (select && !lastSelect) {
            Alliance picked = gamepad1.dpad_right ? Alliance.BLUE : Alliance.RED;
            if (picked != alliance) seedAlliance(picked);
        }
        lastSelect = select;

        robot.turret.initLoop(false); // Holds still.
        Pose start = LeavePaths.start(alliance);
        Telemetry.log("== LEAVE AUTO ==", (startDelayS > 0 ? String.format("waits %.0fs, then drives", startDelayS) : "drives at PLAY")
                + " to park: no shooting, no intake");
        Telemetry.log("Alliance", alliance + " (G1 D-pad left RED / right BLUE)");
        Telemetry.log("Put robot at START", String.format("(%.1f, %.1f) heading %.0f", start.x(), start.y(), Math.toDegrees(start.heading())));
        if (follower != null) {
            follower.localizer.update(); // Localizer only: follower.update() would drive.
            Pose pose = follower.pose();
            PoseStorage.save(pose);
            PedroDrawing.drawFollower(follower, history);
            Telemetry.log("Odometry pose", String.format("(%.1f, %.1f) %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            double off = Math.hypot(pose.x() - start.x(), pose.y() - start.y());
            double turnOff = Math.abs(Math.toDegrees(Math.atan2(Math.sin(pose.heading() - start.heading()),
                    Math.cos(pose.heading() - start.heading()))));
            // The robot sits on the start pose in INIT, so any other reading means the Pinpoint dropped or reset the pose.
            if ((off > 1.0 || turnOff > 2.0) && now() - startWrittenAt > 0.3) {
                follower.setPose(start);
                startWrittenAt = now();
                robot.turret.poseReset();
                startReapplied++;
            }
            if (startReapplied > 0)
                Telemetry.log("WARNING", String.format("Pinpoint lost the start pose, re-applied x%d (last read %.1f in / %.0f deg off): check its cable",
                        startReapplied, off, turnOff));
        }
        if (error != null) Telemetry.log("DRIVE ERROR", error);
        Telemetry.log("Status", error == null ? "Ready - press PLAY" : "NO DRIVE: the robot will not move");
        // Lights: red = initialization failed, blue fade (as in TeleOp INIT) = ready for PLAY.
        if (error != null) balls.init(now(), BallSensorConfig.INIT_FAILED_POSITION);
        else balls.init(now());
    }

    // ---------------------------------------------------------------- PLAY

    @Override
    public void start() {
        startTime = now();
        if (follower == null) {
            result = "No follower: robot did not move";
            return;
        }
        waiting = true;
    }

    @Override
    public void periodic() {
        double now = now(), elapsed = now - startTime;
        balls.update(now, follower == null ? Double.NaN : Math.hypot(follower.velocity().vx, follower.velocity().vy));
        Telemetry.log("== LEAVE AUTO ==", alliance.toString());
        Telemetry.log("Status", result);
        Telemetry.log("Time", String.format("%.1fs", elapsed));
        if (follower == null) {
            robot.turret.update(Double.NaN, Double.NaN, Double.NaN, 0, 0, true);
            Telemetry.log("DRIVE ERROR", error);
            return;
        }

        if (waiting && elapsed >= startDelayS) {
            waiting = false;
            driving = true;
            driveStart = now;
            follower.follow(LeavePaths.toPark(alliance));
            result = "Driving to park";
        }
        if (waiting) {
            follower.localizer.update(); // Localizer only, as in INIT: the drive motors stay off.
            result = String.format("Waiting, drives in %.1fs", startDelayS - elapsed);
        } else {
            follower.update(); // The only follower.update() in this OpMode.
            if (driving) driveLoops++;
        }
        Pose pose = follower.pose();
        PoseStorage.save(pose); // TeleOp starts from here.
        PedroDrawing.drawFollower(follower, history);
        robot.turret.update(pose.x(), pose.y(), pose.heading(), follower.velocity().omega, 0, true); // Held still.
        double speed = Math.hypot(follower.velocity().vx, follower.velocity().vy);

        if (driving) {
            double driven = now - driveStart;
            if (driven < MIN_DRIVE_S || speed >= STALL_SPEED_IN_S) slowSince = Double.NaN;
            else if (Double.isNaN(slowSince)) slowSince = now;
            String why = driveLoops > 2 && !follower.isBusy() ? "path finished" // One update first so isBusy reflects the path.
                    : !Double.isNaN(slowSince) && now - slowSince >= STALL_S ? "stopped (against the wall)"
                    : driven >= TIMEOUT_S ? "timed out" : null;
            if (why != null) {
                driving = false;
                follower.hold(pose); // Stay here; never keep pushing at an end point inside the wall.
                Pose end = LeavePaths.toPark(alliance).endPose();
                result = String.format("Done at %.1fs: %s, %.1f in from the drawn end", elapsed, why,
                        Math.hypot(pose.x() - end.x(), pose.y() - end.y()));
            }
        }
        Telemetry.log("Pose", String.format("(%.1f, %.1f) %.0f deg, %.0f in/s", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()), speed));
    }

    /** STOP (or the 30 s end). Every step runs even if an earlier one throws. Servos keep their last position. */
    @Override
    public void end() {
        balls.off();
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
    }
}
