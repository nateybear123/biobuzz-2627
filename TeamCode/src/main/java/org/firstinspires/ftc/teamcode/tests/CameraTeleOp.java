package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import org.firstinspires.ftc.teamcode.config.DriveConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.dashboard.SlothboardTelemetry;
import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;
import org.firstinspires.ftc.teamcode.turret.AimConfig;
import org.firstinspires.ftc.teamcode.turret.ShotGate;
import org.firstinspires.ftc.teamcode.turret.ShotTable;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Full-robot TeleOp WITHOUT Pinpoint or Pedro: robot-centric driving straight to the motors, and
 * the turret aims with the Limelight alone (centers this alliance's CELL tags). Flywheel speed
 * comes from the tag distance through the shot table. Drive motor names and directions copy
 * NoTurretTeleOp (tested on this robot).
 *
 * ONE controller (gamepad1):
 *   INIT: D-pad left RED / right BLUE (which tags the turret tracks).
 *   Left stick drive, right stick X turn. Strafe fixes: Slothboard "Drivetrain" RAW_* switches.
 *   Y = tag tracking on/off (on at start). Hold D-pad left/right = manual turret.
 *   Hold BACK = freeze turret. Right stick button = flower pulley down/up.
 *   A/B/X intake on/off/reverse, D-pad up/down intake power.
 *   Right bumper = flywheel on (speed from tag distance), left bumper = flywheel off.
 *   Hold right trigger = SHOOT: flywheel on; the blocker opens and the intake feeds once the turret
 *   is on the tags and the flywheel is at speed. Hold left trigger = force the blocker open.
 */
@NextTeleop(name = "Camera TeleOp (no Pinpoint)", group = "Tests")
public class CameraTeleOp extends NextOpMode {
    private final QualRobot robot;
    private final ShotGate gate = new ShotGate();
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private String driveError, imuError;
    private IMU imu;
    private boolean track = true, flywheelOn, lastSelect;

    public CameraTeleOp(QualRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        SlothboardTelemetry.install();
        this.robot = robot;
        robot.initialize(hardwareMap); // The turret zeros from the absolute encoder here, no motion.
        frontLeft = driveMotor("frontLeft", DcMotorSimple.Direction.FORWARD);
        backLeft = driveMotor("backLeft", DcMotorSimple.Direction.FORWARD);
        frontRight = driveMotor("frontRight", DcMotorSimple.Direction.REVERSE);
        backRight = driveMotor("backRight", DcMotorSimple.Direction.REVERSE);
        if (DriveConfig.USE_HUB_IMU) {
            imu = hardwareMap.tryGet(IMU.class, "imu");
            if (imu == null) imuError = "No \"imu\" in the Robot Configuration: turret will not hold while turning";
            else {
                try {
                    imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(DriveConfig.HUB_LOGO, DriveConfig.HUB_USB)));
                    imu.resetYaw();
                } catch (RuntimeException e) {
                    imuError = "IMU setup failed (HUB_LOGO / HUB_USB): " + e.getMessage();
                    imu = null;
                }
            }
        }
    }

    /** Robot heading, radians counterclockwise; NaN without the IMU. */
    private double heading() {
        return imu == null || !DriveConfig.USE_HUB_IMU ? Double.NaN
                : imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    private double turnRate() {
        return imu == null || !DriveConfig.USE_HUB_IMU ? 0
                : imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;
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
        boolean select = gamepad1.dpad_left || gamepad1.dpad_right;
        if (select && !lastSelect) AimConfig.BLUE_ALLIANCE = gamepad1.dpad_right;
        lastSelect = select;
        robot.turret.initLoop(false); // Hold still.
        Telemetry.log("Alliance", AimConfig.BLUE_ALLIANCE ? "BLUE (D-pad to change)" : "RED (D-pad to change)");
        Telemetry.log("Turret", robot.turret.status());
        Telemetry.log("Limelight", robot.turret.tagNote());
        if (driveError != null) Telemetry.log("Drive", driveError);
        if (imuError != null) Telemetry.log("IMU", imuError);
        Telemetry.log("Robot heading (deg, + = turned left)", Math.toDegrees(heading()));
        Telemetry.log("Status", "Ready - press PLAY");
    }

    @Override
    public void start() {
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
        CommandGamepad operator = new CommandGamepad(gamepad1);
        operator.rightStickButton().onTrue(robot.flowerIntakePulley.toggle());
        operator.a().onTrue(robot.intake.turnOn());
        operator.b().onTrue(robot.intake.turnOff());
        operator.x().onTrue(robot.intake.reverse());
        operator.dpadUp().onTrue(robot.intake.increaseSpeed());
        operator.dpadDown().onTrue(robot.intake.decreaseSpeed());
        operator.rightBumper().onTrue(robot.flywheel.instant(() -> flywheelOn = true));
        operator.leftBumper().onTrue(robot.flywheel.instant(() -> {
            flywheelOn = false;
            robot.flywheel.stopImmediately();
        }));
        operator.y().onTrue(robot.turret.instant(() -> track = !track));
    }

    @Override
    public void periodic() {
        // Robot-centric mecanum, standard mix. Stick Y is negative when pushed up; X is + to the right.
        double forward = -gamepad1.left_stick_y, turn = gamepad1.right_stick_x;
        double strafe = DriveConfig.RAW_INVERT_STRAFE ? -gamepad1.left_stick_x : gamepad1.left_stick_x;
        double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        double fl = (forward + strafe + turn) / scale, bl = (forward - strafe + turn) / scale;
        double fr = (forward - strafe - turn) / scale, br = (forward + strafe - turn) / scale;
        setPower(DriveConfig.RAW_SWAP_LEFT_FRONT_BACK ? backLeft : frontLeft, fl);
        setPower(DriveConfig.RAW_SWAP_LEFT_FRONT_BACK ? frontLeft : backLeft, bl);
        setPower(DriveConfig.RAW_SWAP_RIGHT_FRONT_BACK ? backRight : frontRight, fr);
        setPower(DriveConfig.RAW_SWAP_RIGHT_FRONT_BACK ? frontRight : backRight, br);

        // D-pad left turns the turret counterclockwise (left), right clockwise.
        double manual = gamepad1.dpad_left ? TurretConfig.MANUAL_POWER
                : gamepad1.dpad_right ? -TurretConfig.MANUAL_POWER : 0;
        double heading = heading();
        robot.turret.trackTags(track, manual, gamepad1.back, heading, turnRate());

        boolean shoot = gamepad1.right_trigger > 0.5;
        boolean forceOpen = gamepad1.left_trigger > 0.5;
        if (shoot) flywheelOn = true;
        if (flywheelOn) {
            double velocity = ShotTable.velocityFor(robot.turret.distanceToGoal(), robot.turret.tracker().audienceSelected());
            robot.flywheel.setTargetVelocity(Double.isFinite(velocity) ? velocity : ShooterConfig.FALLBACK_VELOCITY);
        }
        boolean ready = robot.turret.readyToShoot(robot.flywheel);
        robot.pollenBlocker.setOpen(gate.update(System.nanoTime() / 1e9, shoot, forceOpen, ready));
        robot.intake.setFeeding(gate.isOpen());

        if (driveError != null) Telemetry.log("Drive", driveError);
        Telemetry.log("READY TO SHOOT", ready);
        Telemetry.log("Blocker / feeding", gate.isOpen() ? "OPEN / feeding" : "closed");
        Telemetry.log("Turret mode", gamepad1.back ? "FROZEN" : manual != 0 ? "MANUAL"
                : !track ? "Tracking OFF (Y)" : !robot.turret.tagsInView() ? "Tracking: no tags (see Limelight line)"
                : robot.turret.homed() ? "TRACKING" : "Tags seen, but turret NOT HOMED (see Turret line)");
        Telemetry.log("Turret", robot.turret.status());
        Telemetry.log("Limelight", robot.turret.tagNote());
        Telemetry.log("Turret angle (deg)", robot.turret.angleDegrees());
        Telemetry.log("Robot heading (deg, + = turned left)", Math.toDegrees(heading));
        if (imuError != null) Telemetry.log("IMU", imuError);
        Telemetry.log("Aim error (deg)", robot.turret.errorDegrees());
        Telemetry.log("Tag distance (in)", robot.turret.distanceToGoal());
        Telemetry.log("Flywheel target/actual", String.format("%.0f / %.0f",
                robot.flywheel.getGoalVelocity(), robot.flywheel.getCurrentVelocity()));
        Telemetry.log("Intake power", String.format("%.2f", robot.intake.getPower()));
        Telemetry.log("Flower pulley", robot.flowerIntakePulley.status());
    }

    @Override
    public void end() {
        robot.stopAll();
        setPower(frontLeft, 0);
        setPower(backLeft, 0);
        setPower(frontRight, 0);
        setPower(backRight, 0);
    }
}
