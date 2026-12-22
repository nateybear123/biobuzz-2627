package org.firstinspires.ftc.teamcode.qualifiers;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TransferConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.dashboard.PidTelemetry;
import org.firstinspires.ftc.teamcode.dashboard.SlothboardTelemetry;
import org.firstinspires.ftc.teamcode.subsystems.BallIndicator;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.turret.AimConfig;
import org.firstinspires.ftc.teamcode.turret.LastBallBoost;
import org.firstinspires.ftc.teamcode.turret.ShotGate;
import org.firstinspires.ftc.teamcode.turret.ShotTable;

import com.qualcomm.robotcore.hardware.Gamepad;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * One or two drivers, picked in INIT with gamepad1 Y (locked at PLAY). Xbox labels.
 * ONE controller (gamepad1): sticks drive/turn; LT toggle flywheel; hold RT to shoot: the blocker opens once
 * READY (aimed + at speed), or after TELEOP_FORCE_OPEN_AFTER_S anyway, stays open while held, and the intake
 * feeds while it is open. RB toggle intake; hold LB reverse; Y switch CELL; B stop intake/flywheel and close
 * blocker; A toggle ramp; D-pad left/right jog turret and stay manual; START toggles tracking.
 * TWO controllers: gamepad1 (driver) sticks, RB/LB intake, A ramp, B stop intake, BACK, both stick buttons.
 * gamepad2 (operator) LT flywheel, RT shoot, Y switch CELL, B stop flywheel and close blocker, right stick
 * left/right jog turret and stay manual, START toggles tracking, D-pad up/down trim. Starts in manual. Flywheel speed comes from the distance to the CELL
 * (ShotTable / regression); D-pad up/down trims it +/- FLYWHEEL_TRIM_STEP for the rest of the match.
 * Both stick buttons reset heading. BACK retains the start-pose reset (robot must be at START).
 * INIT: D-pad left/right alliance; square use start pose; START re-zero; BACK cancel homing;
 * left stick button sets the current barrel position to forward, overriding the saved zero.
 */
@NextTeleop(name = "Qual TeleOp", group = "Qualifiers")
public class QualTeleOp extends NextOpMode {
    private final QualRobot robot;
    private final DriveAim drive;
    private final BallIndicator balls;
    private final TeleOpControls controls = new TeleOpControls();
    private final LastBallBoost lastBallBoost = new LastBallBoost();
    private final ShotGate gate = new ShotGate();
    /** When the blocker last started waiting for READY while RT is held. */
    private double waitingSince = Double.NaN;
    private boolean lastStart, lastForward, lastModeToggle;
    /** Rumble strength last sent to gamepad1 / gamepad2; NaN = not sent yet. */
    private final double[] rumbleSent = {Double.NaN, Double.NaN};
    /** Picked in INIT (gamepad1 Y); fixed once PLAY is pressed. */
    private boolean twoDrivers;
    /** Operator right stick deadband before the turret jogs. */
    private static final double TURRET_STICK_DEADBAND = 0.15;
    /** D-pad up/down flywheel trim step, ticks/s. */
    private static final double FLYWHEEL_TRIM_STEP = 20;

    // NextFTC constructs this when INIT is pressed and injects the robot.
    public QualTeleOp(QualRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        SlothboardTelemetry.install(); // Telemetry.log also goes to Slothboard.
        this.robot = robot;
        robot.initialize(hardwareMap);
        drive = new DriveAim(hardwareMap);
        balls = new BallIndicator(hardwareMap);
    }

    @Override
    public void disabledPeriodic() {
        balls.init(System.nanoTime() / 1e9);
        drive.initLoop(gamepad1, robot.turret);
        if (gamepad1.start && !lastStart) robot.turret.startHoming(); // Before the match only.
        lastStart = gamepad1.start;
        robot.turret.initLoop(gamepad1.back);
        boolean forward = gamepad1.left_stick_button && !gamepad1.right_stick_button;
        if (forward && !lastForward && !robot.turret.homing()) robot.turret.setForwardInInit();
        lastForward = gamepad1.left_stick_button;
        if (gamepad1.y && !lastModeToggle) twoDrivers = !twoDrivers;
        lastModeToggle = gamepad1.y;
        Telemetry.log("CONTROLLERS", (twoDrivers ? "TWO (driver G1 + operator G2)" : "ONE (G1 only)")
                + " | G1 Y to change");
        Telemetry.log("Alliance", AimConfig.BLUE_ALLIANCE ? "BLUE (G1 D-pad to change)" : "RED (G1 D-pad to change)");
        Telemetry.log("Pose", drive.poseSource());
        Telemetry.log("Robot coordinates", drive.poseCoordinates());
        Telemetry.log("Turret angle (forward = 0 deg)", robot.turret.angleDegrees());
        Telemetry.log("Start CELL", robot.turret.targetName());
        Telemetry.log("Turret", robot.turret.status());
        Telemetry.log("Turret zero", "Only when pointing forward: G1 left stick click sets 0 deg");
        if (!robot.turret.homed() && robot.turret.hasHomeSwitch())
            Telemetry.log("Homing", "G1 START in INIT (pre-match only)");
        if (drive.error() != null) Telemetry.log("Drive", drive.error());
        Telemetry.log("Turret controls", "Starts manual | START toggles tracking");
        Telemetry.log("Status", robot.turret.homed() ? "Check turret angle before PLAY" : "Turret blocked - needs zero");
    }

    @Override
    public void start() {
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
        new CommandGamepad(gamepad1).a().onTrue(robot.flowerIntakePulley.toggle());
        robot.turret.setMode(Turret.Mode.MANUAL);

        new CommandGamepad(twoDrivers ? gamepad2 : gamepad1).y().onTrue(robot.turret.switchTarget());
        // No turret power commands: Turret.update below is the only turret motor writer.
    }

    @Override
    public void periodic() {
        drive.drive(gamepad1);
        balls.update(System.nanoTime() / 1e9, drive.follower() == null ? Double.NaN
                : Math.hypot(drive.follower().velocity().vx, drive.follower().velocity().vy));
        Gamepad shooter = twoDrivers ? gamepad2 : gamepad1;
        double manual = twoDrivers
                ? controls.turretManual(TeleOpControls.stickPower(gamepad2.right_stick_x, TURRET_STICK_DEADBAND),
                        gamepad2.start)
                : controls.turretDirection(gamepad1.dpad_left, gamepad1.dpad_right, gamepad1.start);
        boolean tracking = robot.turret.getMode() != Turret.Mode.MANUAL;
        if (controls.tracking != tracking) {
            // setMode falls back to odometry when the camera is unavailable or uncalibrated.
            robot.turret.setMode(controls.tracking ? Turret.Mode.ODOMETRY_AND_CAMERA : Turret.Mode.MANUAL);
        }
        drive.aim(robot.turret, manual * TurretConfig.MANUAL_POWER, false);

        controls.update(gamepad1.right_bumper, gamepad1.b, gamepad1.left_bumper,
                shooter.left_trigger, shooter.right_trigger > 0.5, shooter.b);
        double now = System.nanoTime() / 1e9;
        double trim = controls.flywheelTrim(shooter.dpad_up, shooter.dpad_down, FLYWHEEL_TRIM_STEP);
        double base = ShotTable.velocityFor(robot.turret.distanceToGoal(), robot.turret.tracker().audienceSelected());
        boolean fromDistance = Double.isFinite(base);
        double boost = lastBallBoost.update(now, gate.isOpen());
        double velocity = Math.max(0, (fromDistance ? base : ShooterConfig.FALLBACK_VELOCITY) + trim + boost);
        if (controls.flywheelOn) {
            robot.flywheel.setTargetVelocity(velocity);
        } else {
            robot.flywheel.stopImmediately();
        }
        rumble(0, gamepad1, controls.intakeOn || controls.reverse ? ShooterConfig.INTAKE_RUMBLE : 0);
        rumble(1, gamepad2, controls.flywheelOn ? ShooterConfig.FLYWHEEL_RUMBLE : 0);
        boolean aligned = robot.turret.aligned();
        boolean atSpeed = robot.flywheel.getGoalVelocity() > 0 && robot.flywheel.isAtSpeed();
        boolean ready = aligned && atSpeed;
        // RT: open once READY; held long enough it opens anyway, but never into a stopped flywheel.
        // Timed per wait, not per RT press: with RECHECK_BETWEEN_SHOTS each ball gets its own wait.
        if (!controls.shoot || gate.isOpen()) waitingSince = Double.NaN;
        else if (Double.isNaN(waitingSince)) waitingSince = now;
        boolean force = controls.shoot && controls.flywheelOn
                && now - waitingSince >= TransferConfig.TELEOP_FORCE_OPEN_AFTER_S;
        boolean open = gate.update(now, controls.shoot, force, ready);
        robot.pollenBlocker.setOpen(open);
        robot.intake.setRunning(controls.intakeOn, controls.reverse);
        robot.intake.setFeeding(open); // Pushes balls into the flywheel; R1 choice returns after.

        // NextFTC updates mechanisms, commands, triggers, and telemetry after this.
        if (drive.error() != null) Telemetry.log("Drive", drive.error());
        Telemetry.log("Controllers", twoDrivers ? "TWO: G2 shoots/aims" : "ONE");
        Telemetry.log("Ball sensor (lights green = 4)", balls.status());
        Telemetry.log("READY TO SHOOT", ready);
        Telemetry.log("Shoot (RT)", open ? (ready ? "FEEDING" : "FEEDING (forced, not ready)")
                : controls.shoot ? "waiting for READY" : "-");
        Telemetry.log("Flywheel (LT)", controls.flywheelOn ? "ON" : "off");
        Telemetry.log("Flywheel speed", String.format("%.0f ticks/s (%s, trim %+.0f D-pad up/down%s)", velocity,
                fromDistance ? "from distance" : "NO DISTANCE: fallback", trim,
                boost != 0 ? String.format(", LAST BALL %+.0f", boost) : ""));
        Telemetry.log("Flywheel target/actual (ticks/s)", String.format("%.0f / %.0f",
                robot.flywheel.getGoalVelocity(), robot.flywheel.getCurrentVelocity()));
        Telemetry.log("Flywheel at speed", atSpeed);
        Telemetry.log("Battery (V)", String.format("%.2f", robot.flywheel.getBatteryVoltage()));
        Telemetry.log("Turret aligned", aligned);
        Telemetry.log("Flower pulley", robot.flowerIntakePulley.status());
        Telemetry.log("Target CELL", robot.turret.targetName());
        Telemetry.log("Turret", robot.turret.status());
        Telemetry.log("Turret angle / target / power", String.format("%.1f / %.1f deg / %.2f",
                robot.turret.angleDegrees(), robot.turret.targetDegrees(), robot.turret.motorPower()));
        if (!drive.poseSeeded()) Telemetry.log("AIM BLOCKED", "No robot pose: automatic aiming unavailable");
        Telemetry.log("Turret mode", robot.turret.getMode() + (controls.tracking
                ? " | START stops" : " | START tracks"));
        Telemetry.log("Goal bearing (deg from forward)", robot.turret.desiredDegrees());
        Telemetry.log("Vision", robot.turret.visionLocked() ? "Locked" : robot.turret.tracker().lastFrameNote());
        Telemetry.log("Distance (in)", robot.turret.distanceToGoal());
        Telemetry.log("Aim error (deg)", robot.turret.errorDegrees());
        Telemetry.log("Intake power", robot.intake.getPower());
        Telemetry.log("Pose", drive.poseSource());
        Telemetry.log("Robot coordinates", drive.poseCoordinates());
        PidTelemetry.log(robot);
    }

    /** The gamepad rumbles at this strength until changed; only sent when it changes. */
    private void rumble(int index, Gamepad g, double strength) {
        strength = Math.max(0, Math.min(1, strength));
        if (strength == rumbleSent[index]) return;
        rumbleSent[index] = strength;
        if (strength > 0) g.rumble(strength, strength, Gamepad.RUMBLE_DURATION_CONTINUOUS);
        else g.stopRumble();
    }

    @Override
    public void end() {
        balls.off();
        rumble(0, gamepad1, 0);
        rumble(1, gamepad2, 0);
        robot.stopAll();
        drive.stop();
    }
}
