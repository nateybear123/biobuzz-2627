package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.dashboard.PidTelemetry;
import org.firstinspires.ftc.teamcode.dashboard.SlothboardTelemetry;
import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;
import org.firstinspires.ftc.teamcode.turret.ShotGate;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Test TeleOp for everything EXCEPT the turret: drive, intake, flower pulley, pollen blocker and
 * the flywheel (shooter). The turret (motor, limit switch, Limelight) is never touched, so it does
 * not need to be in the Robot Configuration. "flywheel" must be configured.
 * There is no turret, so no distance to the goal: the flywheel runs at a speed you pick with the
 * D-pad. Use this to find speeds that score and fill in config/ShooterConfig.SHOT_TABLE.
 * Drives the four motors directly (no Pedro, no Pinpoint needed). Names and directions copy
 * pedro/Constants.drivetrainConfig; keep them in sync.
 *
 * One controller (gamepad1):
 *   Left stick drive, right stick X turn (robot-centric).
 *   A/B/X intake on/off/reverse, D-pad up/down intake power.
 *   Left bumper = flower pulley down/up. Y = toggle pollen blocker open/closed (manual).
 *   Right bumper = flywheel on/off. D-pad right/left = flywheel speed +/- FLYWHEEL_STEP.
 *   Hold right trigger = SHOOT: flywheel spins up; once it is at speed the blocker opens and the
 *     intake feeds; both stop on release (flywheel keeps spinning if it was toggled on).
 *   Hold left trigger = FORCE FEED: blocker open + intake feeding, without waiting for speed.
 */
@NextTeleop(name = "Shooter TeleOp (no turret)", group = "Tests")
public class ShooterTeleOp extends NextOpMode {
    /** Flywheel speeds are encoder ticks/second, same units as Flywheel and ShotTable. */
    private static final double FLYWHEEL_START_SPEED = 1500.0;
    private static final double FLYWHEEL_STEP = 50.0;
    private static final double FLYWHEEL_MAX_SPEED = 3000.0;

    private final QualRobot robot;
    private final ShotGate gate = new ShotGate();
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private String driveError;
    private boolean blockerOpen, flywheelOn;
    private double flywheelSpeed = FLYWHEEL_START_SPEED;

    public ShooterTeleOp(QualRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        SlothboardTelemetry.install();
        this.robot = robot;
        // Not robot.initialize(): that would also set up the turret, which is not attached.
        robot.intake.initialize(hardwareMap);
        robot.flywheel.initialize(hardwareMap);
        robot.pollenBlocker.initialize();
        robot.flowerIntakePulley.initialize();
        frontLeft = driveMotor("frontLeft", DcMotorSimple.Direction.FORWARD);
        backLeft = driveMotor("backLeft", DcMotorSimple.Direction.FORWARD);
        frontRight = driveMotor("frontRight", DcMotorSimple.Direction.REVERSE);
        backRight = driveMotor("backRight", DcMotorSimple.Direction.REVERSE);
    }

    private DcMotor driveMotor(String name, DcMotorSimple.Direction direction) {
        DcMotor motor = hardwareMap.tryGet(DcMotor.class, name);
        if (motor == null) {
            driveError = (driveError == null ? "Missing in Robot Configuration: " : driveError + ", ") + name;
            return null;
        }
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
        return motor;
    }

    private static void setPower(DcMotor motor, double power) {
        if (motor != null) motor.setPower(power);
    }

    @Override
    public void disabledPeriodic() {
        if (driveError != null) Telemetry.log("Drive", driveError);
        Telemetry.log("Status", "Ready - press PLAY (turret disabled)");
    }

    @Override
    public void start() {
        blockerOpen = false;
        flywheelOn = false;
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
        CommandGamepad pad = new CommandGamepad(gamepad1);
        pad.leftBumper().onTrue(robot.flowerIntakePulley.toggle());
        pad.a().onTrue(robot.intake.turnOn());
        pad.b().onTrue(robot.intake.turnOff());
        pad.x().onTrue(robot.intake.reverse());
        pad.dpadUp().onTrue(robot.intake.increaseSpeed());
        pad.dpadDown().onTrue(robot.intake.decreaseSpeed());
        pad.y().onTrue(robot.pollenBlocker.instant(() -> blockerOpen = !blockerOpen));
        pad.rightBumper().onTrue(robot.flywheel.instant(() -> flywheelOn = !flywheelOn));
        pad.dpadRight().onTrue(robot.flywheel.instant(() -> changeFlywheelSpeed(FLYWHEEL_STEP)));
        pad.dpadLeft().onTrue(robot.flywheel.instant(() -> changeFlywheelSpeed(-FLYWHEEL_STEP)));
    }

    private void changeFlywheelSpeed(double delta) {
        flywheelSpeed = Math.max(0.0, Math.min(FLYWHEEL_MAX_SPEED, flywheelSpeed + delta));
    }

    @Override
    public void periodic() {
        // Robot-centric mecanum. Stick Y is negative when pushed up; X is positive to the right.
        double forward = -gamepad1.left_stick_y, strafe = gamepad1.left_stick_x, turn = gamepad1.right_stick_x;
        double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        setPower(frontLeft, (forward + strafe + turn) / scale);
        setPower(backLeft, (forward - strafe + turn) / scale);
        setPower(frontRight, (forward - strafe - turn) / scale);
        setPower(backRight, (forward + strafe - turn) / scale);

        boolean shoot = gamepad1.right_trigger > 0.5;
        boolean forceFeed = gamepad1.left_trigger > 0.5;

        // Flywheel: spin while toggled on or while SHOOT is held. Flywheel.periodic sends it.
        if (flywheelOn || shoot) robot.flywheel.setTargetVelocity(flywheelSpeed);
        else if (robot.flywheel.getGoalVelocity() != 0.0) robot.flywheel.stopImmediately();

        boolean atSpeed = robot.flywheel.getGoalVelocity() > 0.0 && robot.flywheel.isAtSpeed();
        boolean feed = gate.update(System.nanoTime() / 1e9, shoot, forceFeed, atSpeed);
        robot.pollenBlocker.setOpen(blockerOpen || feed);
        robot.intake.setFeeding(feed);

        if (driveError != null) Telemetry.log("Drive", driveError);
        Telemetry.log("Flywheel", flywheelOn || shoot ? "ON" : "off");
        Telemetry.log("Flywheel set speed (ticks/s)", String.format("%.0f", flywheelSpeed));
        Telemetry.log("Flywheel target/actual", String.format("%.0f / %.0f",
                robot.flywheel.getGoalVelocity(), robot.flywheel.getCurrentVelocity()));
        Telemetry.log("At speed", atSpeed);
        Telemetry.log("Pollen blocker", blockerOpen || feed ? "OPEN" : "closed");
        Telemetry.log("Feeding", feed);
        PidTelemetry.flywheel(robot.flywheel);
        Telemetry.log("Flower pulley", robot.flowerIntakePulley.isDown() ? "DOWN" : "up");
        Telemetry.log("Intake power", String.format("%.2f", robot.intake.getPower()));
        Telemetry.log("Intake speed setting", String.format("%.2f", robot.intake.getSpeed()));
    }

    @Override
    public void end() {
        robot.intake.stopImmediately();
        robot.flywheel.stopImmediately();
        setPower(frontLeft, 0);
        setPower(backLeft, 0);
        setPower(frontRight, 0);
        setPower(backRight, 0);
    }
}
