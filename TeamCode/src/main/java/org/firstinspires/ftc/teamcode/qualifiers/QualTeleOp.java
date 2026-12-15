package org.firstinspires.ftc.teamcode.qualifiers;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.dashboard.PidTelemetry;
import org.firstinspires.ftc.teamcode.dashboard.SlothboardTelemetry;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.turret.AimConfig;
import org.firstinspires.ftc.teamcode.turret.ShotGate;
import org.firstinspires.ftc.teamcode.turret.ShotTable;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Driver (gamepad1): left stick drive, right stick X turn, field-centric. BACK = robot is at the
 * configured start pose, reset odometry. Both stick buttons = robot faces straight away from your
 * alliance wall, reset heading only. A = flower pulley down / up.
 *
 * Operator (gamepad2):
 *   INIT  - D-pad left RED / right BLUE. X = robot is at its start pose (drop any AUTO pose).
 *           START = home the turret now (only before the match, never in the AUTO-to-TELEOP gap;
 *           otherwise it homes on PLAY). BACK cancels.
 *   Left stick button (any time the turret is not homed): turret is pointing straight forward.
 *   A/B/X intake on/off/reverse, D-pad up/down intake speed.
 *   Right bumper: flywheel on, speed from distance. Left bumper: flywheel off.
 *   Hold right trigger: SHOOT. Flywheel spins up; once the turret is aimed and the flywheel is
 *   at speed the pollen blocker opens and the intake feeds; both stop when released.
 *   Hold left trigger: force the blocker open (override when aiming is not calibrated).
 *   Y: switch CELL. D-pad left: odometry only. D-pad right: odometry + Limelight.
 *   START: re-home turret on the limit switch. Right stick X: manual turret. Hold BACK: freeze turret.
 */
@NextTeleop(name = "Qual TeleOp", group = "Qualifiers")
public class QualTeleOp extends NextOpMode {
    private final QualRobot robot;
    private final DriveAim drive;
    private final ShotGate gate = new ShotGate();
    private boolean autoFlywheel, lastStart;

    // NextFTC constructs this when INIT is pressed and injects the robot.
    public QualTeleOp(QualRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        SlothboardTelemetry.install(); // Telemetry.log also goes to Slothboard.
        this.robot = robot;
        robot.initialize(hardwareMap);
        drive = new DriveAim(hardwareMap);
    }

    @Override
    public void disabledPeriodic() {
        drive.initLoop(gamepad2, robot.turret);
        if (gamepad2.start && !lastStart) robot.turret.startHoming(); // Before the match only.
        lastStart = gamepad2.start;
        robot.turret.initLoop(gamepad2.back);
        if (gamepad2.left_stick_button) robot.turret.confirmForwardZero();
        Telemetry.log("Alliance", AimConfig.BLUE_ALLIANCE ? "BLUE (G2 D-pad to change)" : "RED (G2 D-pad to change)");
        Telemetry.log("Pose", drive.poseSource());
        Telemetry.log("Turret", robot.turret.homing() || robot.turret.homed() ? robot.turret.status()
                : robot.turret.hasHomeSwitch() ? "Homes on PLAY (G2 START homes now, pre-match only)"
                : "Point forward, press G2 left stick button");
        if (drive.error() != null) Telemetry.log("Drive", drive.error());
        Telemetry.log("Status", "Ready - press PLAY");
    }

    @Override
    public void start() {
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
        new CommandGamepad(gamepad1).a().onTrue(robot.flowerIntakePulley.toggle());
        if (!robot.turret.homed() && !robot.turret.homing() && robot.turret.hasHomeSwitch()) robot.turret.startHoming();

        CommandGamepad operator = new CommandGamepad(gamepad2);
        operator.a().onTrue(robot.intake.turnOn());
        operator.b().onTrue(robot.intake.turnOff());
        operator.x().onTrue(robot.intake.reverse());
        operator.dpadUp().onTrue(robot.intake.increaseSpeed());
        operator.dpadDown().onTrue(robot.intake.decreaseSpeed());

        operator.rightBumper().onTrue(robot.flywheel.instant(() -> autoFlywheel = true));
        operator.leftBumper().onTrue(robot.flywheel.instant(() -> {
            autoFlywheel = false;
            robot.flywheel.stopImmediately();
        }));

        operator.y().onTrue(robot.turret.switchTarget());
        operator.dpadLeft().onTrue(robot.turret.setModeCommand(Turret.Mode.ODOMETRY));
        operator.dpadRight().onTrue(robot.turret.setModeCommand(Turret.Mode.ODOMETRY_AND_CAMERA));
        operator.start().onTrue(robot.turret.home());
        // No turret power commands: Turret.update below is the only turret motor writer.
    }

    @Override
    public void periodic() {
        drive.drive(gamepad1);
        if (gamepad2.left_stick_button) robot.turret.confirmForwardZero(); // Only if not homed.
        double input = gamepad2.right_stick_x;
        drive.aim(robot.turret, Math.abs(input) < 0.1 ? 0 : -input * TurretConfig.MANUAL_POWER, gamepad2.back);

        boolean shoot = gamepad2.right_trigger > 0.5;
        boolean forceOpen = gamepad2.left_trigger > 0.5;
        if (shoot) autoFlywheel = true;
        if (autoFlywheel) {
            double velocity = ShotTable.velocityFor(robot.turret.distanceToGoal());
            robot.flywheel.setTargetVelocity(Double.isFinite(velocity) ? velocity : ShooterConfig.FALLBACK_VELOCITY);
        }
        boolean ready = robot.turret.readyToShoot(robot.flywheel);
        robot.pollenBlocker.setOpen(gate.update(System.nanoTime() / 1e9, shoot, forceOpen, ready));
        robot.intake.setFeeding(gate.isOpen()); // The intake carries balls into the flywheel.

        // NextFTC updates mechanisms, commands, triggers, and te lemetry after this.
        if (drive.error() != null) Telemetry.log("Drive", drive.error());
        Telemetry.log("READY TO SHOOT", ready);
        Telemetry.log("Blocker / feeding", gate.isOpen() ? "OPEN / feeding" : "closed");
        Telemetry.log("Flower pulley", robot.flowerIntakePulley.isDown() ? "DOWN" : "up");
        Telemetry.log("Target CELL", robot.turret.targetName());
        Telemetry.log("Turret", robot.turret.status());
        Telemetry.log("Turret mode", robot.turret.getMode());
        Telemetry.log("Vision", robot.turret.visionLocked() ? "Locked" : robot.turret.tracker().lastFrameNote());
        Telemetry.log("Distance (in)", robot.turret.distanceToGoal());
        Telemetry.log("Aim error (deg)", robot.turret.errorDegrees());
        Telemetry.log("Flywheel target/actual", String.format("%.0f / %.0f",
                robot.flywheel.getGoalVelocity(), robot.flywheel.getCurrentVelocity()));
        Telemetry.log("Intake power", robot.intake.getPower());
        Telemetry.log("Pose", drive.poseSource());
        PidTelemetry.log(robot);
    }

    @Override
    public void end() {
        robot.stopAll();
        drive.stop();
    }
}
