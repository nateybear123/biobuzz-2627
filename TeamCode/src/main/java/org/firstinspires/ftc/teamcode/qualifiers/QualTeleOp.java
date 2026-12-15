package org.firstinspires.ftc.teamcode.qualifiers;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.dashboard.PidTelemetry;
import org.firstinspires.ftc.teamcode.dashboard.SlothboardTelemetry;
import org.firstinspires.ftc.teamcode.turret.AimConfig;
import org.firstinspires.ftc.teamcode.turret.ShotGate;
import org.firstinspires.ftc.teamcode.turret.ShotTable;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Single driver, gamepad1 (PlayStation labels): sticks drive/turn; R2 shoot; L2 force feed;
 * R1 toggle intake; hold L1 reverse; triangle switch CELL; square pre-spin; circle stop
 * intake/flywheel and close blocker; cross toggle ramp; D-pad left/right manual turret.
 * Both stick buttons reset heading. BACK retains the start-pose reset (robot must be at START).
 * INIT: D-pad left/right alliance; square use start pose; START re-zero; BACK cancel homing;
 * left stick button confirm forward zero when no valid sensor zero exists.
 */
@NextTeleop(name = "Qual TeleOp", group = "Qualifiers")
public class QualTeleOp extends NextOpMode {
    private final QualRobot robot;
    private final DriveAim drive;
    private final ShotGate gate = new ShotGate();
    private final TeleOpControls controls = new TeleOpControls();
    private boolean lastStart;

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
        drive.initLoop(gamepad1, robot.turret);
        if (gamepad1.start && !lastStart) robot.turret.startHoming(); // Before the match only.
        lastStart = gamepad1.start;
        robot.turret.initLoop(gamepad1.back);
        if (gamepad1.left_stick_button) robot.turret.confirmForwardZero();
        Telemetry.log("Alliance", AimConfig.BLUE_ALLIANCE ? "BLUE (G1 D-pad to change)" : "RED (G1 D-pad to change)");
        Telemetry.log("Pose", drive.poseSource());
        Telemetry.log("Robot coordinates", drive.poseCoordinates());
        Telemetry.log("Turret angle (forward = 0 deg)", robot.turret.angleDegrees());
        Telemetry.log("Start CELL", robot.turret.targetName());
        Telemetry.log("Turret", robot.turret.homing() || robot.turret.homed() ? robot.turret.status()
                : robot.turret.hasHomeSwitch() ? "Homes on PLAY (G1 START homes now, pre-match only)"
                : "Point forward, press G1 left stick button");
        if (drive.error() != null) Telemetry.log("Drive", drive.error());
        Telemetry.log("Status", "Ready - press PLAY");
    }

    @Override
    public void start() {
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
        new CommandGamepad(gamepad1).a().onTrue(robot.flowerIntakePulley.toggle());
        if (!robot.turret.homed() && !robot.turret.homing() && robot.turret.hasHomeSwitch()) robot.turret.startHoming();

        CommandGamepad driver = new CommandGamepad(gamepad1);
        driver.y().onTrue(robot.turret.switchTarget());
        // No turret power commands: Turret.update below is the only turret motor writer.
    }

    @Override
    public void periodic() {
        drive.drive(gamepad1);
        // D-pad manual override; release to resume automatic aiming. Both directions cancel.
        double manual = (gamepad1.dpad_left ? 1 : 0) - (gamepad1.dpad_right ? 1 : 0);
        drive.aim(robot.turret, manual * TurretConfig.MANUAL_POWER, false);

        controls.update(gamepad1.right_bumper, gamepad1.x, gamepad1.b,
                gamepad1.left_bumper, gamepad1.right_trigger > 0.5, gamepad1.left_trigger > 0.5);
        if (controls.flywheelOn) {
            double velocity = ShotTable.velocityFor(robot.turret.distanceToGoal());
            robot.flywheel.setTargetVelocity(Double.isFinite(velocity) ? velocity : ShooterConfig.FALLBACK_VELOCITY);
        } else {
            robot.flywheel.stopImmediately();
        }
        boolean ready = robot.turret.readyToShoot(robot.flywheel);
        robot.pollenBlocker.setOpen(gate.update(System.nanoTime() / 1e9,
                controls.shoot, controls.forceFeed, ready));
        robot.intake.setRunning(controls.intakeOn, controls.reverse);
        robot.intake.setFeeding(gate.isOpen());

        // NextFTC updates mechanisms, commands, triggers, and telemetry after this.
        if (drive.error() != null) Telemetry.log("Drive", drive.error());
        Telemetry.log("READY TO SHOOT", ready);
        Telemetry.log("Blocker / feeding", gate.isOpen() ? "OPEN / feeding" : "closed");
        Telemetry.log("Flower pulley", robot.flowerIntakePulley.isDown() ? "DOWN" : "up");
        Telemetry.log("Target CELL", robot.turret.targetName());
        Telemetry.log("Turret", robot.turret.status());
        Telemetry.log("Turret angle / target / power", String.format("%.1f / %.1f deg / %.2f",
                robot.turret.angleDegrees(), robot.turret.targetDegrees(), robot.turret.motorPower()));
        if (!drive.poseSeeded()) Telemetry.log("AIM BLOCKED", "No robot pose: automatic aiming unavailable");
        Telemetry.log("Turret mode", robot.turret.getMode());
        Telemetry.log("Vision", robot.turret.visionLocked() ? "Locked" : robot.turret.tracker().lastFrameNote());
        Telemetry.log("Distance (in)", robot.turret.distanceToGoal());
        Telemetry.log("Aim error (deg)", robot.turret.errorDegrees());
        Telemetry.log("Flywheel target/actual", String.format("%.0f / %.0f",
                robot.flywheel.getGoalVelocity(), robot.flywheel.getCurrentVelocity()));
        Telemetry.log("Intake power", robot.intake.getPower());
        Telemetry.log("Pose", drive.poseSource());
        Telemetry.log("Robot coordinates", drive.poseCoordinates());
        PidTelemetry.log(robot);
    }

    @Override
    public void end() {
        robot.stopAll();
        drive.stop();
    }
}
