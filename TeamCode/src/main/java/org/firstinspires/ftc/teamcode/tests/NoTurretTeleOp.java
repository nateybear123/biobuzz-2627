package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Test TeleOp for the robot WITHOUT the turret: drive, intake, pollen blocker and flower pulley.
 * The turret (motor, limit switch, Limelight) is never touched, so it does not need to be in the
 * Robot Configuration. The flywheel is held stopped if it is configured.
 * Drives the four motors directly (no Pedro, no Pinpoint needed). Names and directions copy
 * pedro/Constants.drivetrainConfig; keep them in sync.
 *
 * One controller (gamepad1):
 *   Left stick drive, right stick X turn (robot-centric).
 *   A/B/X intake on/off/reverse, D-pad up/down intake power.
 *   Y = toggle pollen blocker open/closed. Right bumper = flower pulley down/up.
 *   Hold right trigger = FEED: blocker opens and the intake runs at TransferConfig.FEED_SPEED; both stop on release.
 */
@NextTeleop(name = "No-Turret TeleOp", group = "Tests")
public class NoTurretTeleOp extends NextOpMode {
    private final QualRobot robot;
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private String driveError;
    private boolean blockerOpen;

    public NoTurretTeleOp(QualRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        // Not robot.initialize(): that would also set up the turret, which is not attached.
        robot.intake.initialize(hardwareMap);
        robot.pollenBlocker.initialize();
        robot.flowerIntakePulley.initialize();
        // The flywheel mechanism is still updated every loop; keep it at zero if it is wired.
        if (hardwareMap.tryGet(DcMotorEx.class, "flywheel") != null) robot.flywheel.initialize(hardwareMap);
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
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
        CommandGamepad operator = new CommandGamepad(gamepad1);
        operator.rightBumper().onTrue(robot.flowerIntakePulley.toggle());
        operator.a().onTrue(robot.intake.turnOn());
        operator.b().onTrue(robot.intake.turnOff());
        operator.x().onTrue(robot.intake.reverse());
        operator.dpadUp().onTrue(robot.intake.increaseSpeed());
        operator.dpadDown().onTrue(robot.intake.decreaseSpeed());
        operator.y().onTrue(robot.pollenBlocker.instant(() -> blockerOpen = !blockerOpen));
    }

    @Override
    public void periodic() {
        // Robot-centric mecanum. Stick Y is negative when pushed up; X is positive to the right.
        double forward = -gamepad1.left_stick_y, strafe = gamepad1.left_stick_x, turn = gamepad1.right_stick_x;
        double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        // Strafe signs are opposite to the textbook mix: on this robot the standard mix strafed
        // backwards (front/back motors swapped in the configuration, or rollers in the other pattern).
        setPower(frontLeft, (forward - strafe + turn) / scale);
        setPower(backLeft, (forward + strafe + turn) / scale);
        setPower(frontRight, (forward + strafe - turn) / scale);
        setPower(backRight, (forward - strafe - turn) / scale);

        boolean feed = gamepad1.right_trigger > 0.5;
        robot.pollenBlocker.setOpen(blockerOpen || feed);
        robot.intake.setFeeding(feed);

        if (driveError != null) Telemetry.log("Drive", driveError);
        Telemetry.log("Pollen blocker", blockerOpen || feed ? "OPEN" : "closed");
        Telemetry.log("Feeding", feed);
        Telemetry.log("Flower pulley", robot.flowerIntakePulley.isDown() ? "DOWN" : "up");
        Telemetry.log("Intake power", String.format("%.2f", robot.intake.getPower()));
        Telemetry.log("Intake speed setting", String.format("%.2f", robot.intake.getSpeed()));
    }

    @Override
    public void end() {
        robot.intake.stopImmediately();
        setPower(frontLeft, 0);
        setPower(backLeft, 0);
        setPower(frontRight, 0);
        setPower(backRight, 0);
    }
}
