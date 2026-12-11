package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.dashboard.PidTelemetry;
import org.firstinspires.ftc.teamcode.dashboard.SlothboardTelemetry;
import org.firstinspires.ftc.teamcode.qualifiers.DriveAim;
import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;

import java.util.ArrayList;
import java.util.List;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Builds the distance-to-flywheel table. Drive to a spot, let the turret lock, adjust the speed
 * until shots score, then press START to record (distance, velocity). Copy the logged points
 * into ShooterConfig.SHOT_TABLE (live on Slothboard, or paste into config/ShooterConfig).
 *
 * gamepad1 drives. gamepad2: D-pad up/down velocity +-50, right bumper flywheel on, left bumper
 * off, A/B/X intake on/off/reverse, Y switch CELL, START record point, right stick manual turret.
 * Hold right trigger to shoot (blocker opens and intake feeds once aimed and at speed); left
 * trigger forces it open. gamepad1 A: flower pulley down / up.
 */
@NextTeleop(name = "Shot Tuning", group = "Turret tests")
public class ShotTuning extends NextOpMode {
    private static final double STEP = 50;
    private final QualRobot robot;
    private final DriveAim drive;
    private final List<String> points = new ArrayList<>();
    private final ShotGate gate = new ShotGate();
    private double velocity = 1500;
    private boolean spinning, lastStart;

    public ShotTuning(QualRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        SlothboardTelemetry.install();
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
        Telemetry.log("Alliance", AimConfig.BLUE_ALLIANCE ? "BLUE" : "RED");
        Telemetry.log("Pose", drive.poseSource());
        if (drive.error() != null) Telemetry.log("Drive", drive.error());
    }

    @Override
    public void start() {
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
        new CommandGamepad(gamepad1).a().onTrue(robot.flowerIntakePulley.toggle());
        if (!robot.turret.homed() && !robot.turret.homing() && robot.turret.hasHomeSwitch()) robot.turret.startHoming();
        CommandGamepad operator = new CommandGamepad(gamepad2);
        operator.dpadUp().onTrue(robot.flywheel.instant(() -> velocity += STEP));
        operator.dpadDown().onTrue(robot.flywheel.instant(() -> velocity = Math.max(0, velocity - STEP)));
        operator.rightBumper().onTrue(robot.flywheel.instant(() -> spinning = true));
        operator.leftBumper().onTrue(robot.flywheel.instant(() -> {
            spinning = false;
            robot.flywheel.stopImmediately();
        }));
        operator.a().onTrue(robot.intake.turnOn());
        operator.b().onTrue(robot.intake.turnOff());
        operator.x().onTrue(robot.intake.reverse());
        operator.y().onTrue(robot.turret.switchTarget());
        operator.start().onTrue(robot.flywheel.instant(this::record));
    }

    private void record() {
        double distance = robot.turret.distanceToGoal();
        String point = String.format("{%.1f, %.0f},", distance, velocity);
        points.add(point);
        RobotLog.ii("ShotTuning", point);
    }

    @Override
    public void periodic() {
        drive.drive(gamepad1);
        if (gamepad2.left_stick_button) robot.turret.confirmForwardZero(); // Only if not homed.
        double input = gamepad2.right_stick_x;
        drive.aim(robot.turret, Math.abs(input) < 0.1 ? 0 : -input * TurretConfig.MANUAL_POWER, gamepad2.back);
        if (spinning) robot.flywheel.setTargetVelocity(velocity);
        boolean ready = robot.turret.readyToShoot(robot.flywheel);
        robot.pollenBlocker.setOpen(gate.update(System.nanoTime() / 1e9,
                gamepad2.right_trigger > 0.5, gamepad2.left_trigger > 0.5, ready));
        robot.intake.setFeeding(gate.isOpen());
        Telemetry.log("Ready / blocker", ready + " / " + (gate.isOpen() ? "OPEN" : "closed"));

        Telemetry.log("Distance (in)", String.format("%.1f", robot.turret.distanceToGoal()));
        Telemetry.log("Velocity set (ticks/s)", velocity);
        Telemetry.log("Velocity actual", String.format("%.0f", robot.flywheel.getCurrentVelocity()));
        Telemetry.log("Table would use", String.format("%.0f", ShotTable.velocityFor(robot.turret.distanceToGoal())));
        Telemetry.log("Aligned / vision", robot.turret.aligned() + " / " + robot.turret.visionLocked());
        Telemetry.log("Turret", robot.turret.status());
        Telemetry.log("Recorded points", points.size());
        for (int i = Math.max(0, points.size() - 8); i < points.size(); i++) Telemetry.log(points.get(i));
        PidTelemetry.log(robot);
    }

    @Override
    public void end() {
        robot.stopAll();
        drive.stop();
    }
}
