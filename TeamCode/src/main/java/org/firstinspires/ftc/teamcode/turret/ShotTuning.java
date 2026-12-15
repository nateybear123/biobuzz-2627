package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.dashboard.PidTelemetry;
import org.firstinspires.ftc.teamcode.dashboard.SlothboardTelemetry;
import org.firstinspires.ftc.teamcode.qualifiers.DriveAim;
import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Builds the distance-to-flywheel table. Drive to a spot, let the turret lock, adjust the speed
 * until shots score, then press START to record (distance, velocity). Copy the logged points
 * into ShooterConfig.SHOT_TABLE, or fit a straight line. D-pad left undoes the last point;
 * D-pad right applies the current regression to ShooterConfig for this app session. Copy the
 * logged coefficients into ShooterConfig.java to survive app restarts / APK installs.
 * Recording a point means the operator has verified that speed scores; there is no score sensor.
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
    private final List<double[]> points = new ArrayList<>();
    private ShotRegression.Fit fit;
    private String fitNote = "Record successful shots at 4-6 different distances";
    private String recordNote = "START records a speed YOU have verified scores";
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
        operator.dpadLeft().onTrue(robot.flywheel.instant(this::undo));
        operator.dpadRight().onTrue(robot.flywheel.instant(this::applyFit));
    }

    private void record() {
        double distance = robot.turret.distanceToGoal();
        if (!Double.isFinite(distance) || distance <= 0 || !Double.isFinite(velocity) || velocity <= 0) {
            recordNote = "Not recorded: need valid distance and positive speed";
            return;
        }
        if (!spinning || !robot.flywheel.isAtSpeed(velocity)) {
            recordNote = "Not recorded: turn flywheel on and wait for the selected speed";
            return;
        }
        points.add(new double[]{distance, velocity});
        recordNote = "Recorded " + formatPoint(points.get(points.size() - 1));
        RobotLog.ii("ShotTuning", recordNote);
        refit();
    }

    private static String formatPoint(double[] point) {
        return String.format(Locale.US, "{%.3f, %.3f},", point[0], point[1]);
    }

    private void undo() {
        if (!points.isEmpty()) {
            RobotLog.ii("ShotTuning", "UNDO " + formatPoint(points.remove(points.size() - 1)));
            recordNote = "Last sample removed; any previously applied fit is unchanged";
            refit();
        }
    }

    private void refit() {
        try {
            fit = ShotRegression.fit(points.toArray(new double[0][]));
            fitNote = String.format(Locale.US, "ticks/s = %.6f * inches + %.6f", fit.slope, fit.intercept);
            RobotLog.ii("ShotTuning", fitNote);
        } catch (IllegalArgumentException e) {
            fit = null;
            fitNote = e.getMessage();
        }
    }

    private void applyFit() {
        if (fit == null || fit.count < 3 || !Double.isFinite(fit.velocityFor(fit.minDistance))) {
            recordNote = "Not applied: need 3+ samples, different distances, and a valid nonnegative fit";
            return;
        }
        ShooterConfig.REGRESSION_SLOPE = fit.slope;
        ShooterConfig.REGRESSION_INTERCEPT = fit.intercept;
        ShooterConfig.REGRESSION_MIN_DISTANCE = fit.minDistance;
        ShooterConfig.REGRESSION_MAX_DISTANCE = fit.maxDistance;
        ShooterConfig.USE_LINEAR_REGRESSION = true;
        recordNote = "APPLIED for this app session; copy logged values into ShooterConfig.java";
        RobotLog.ii("ShotTuning", recordNote);
        RobotLog.ii("ShotTuning", "REGRESSION_SLOPE = " + fit.slope + "; REGRESSION_INTERCEPT = " + fit.intercept + ";");
        RobotLog.ii("ShotTuning", "REGRESSION_MIN_DISTANCE = " + fit.minDistance
                + "; REGRESSION_MAX_DISTANCE = " + fit.maxDistance + "; USE_LINEAR_REGRESSION = true;");
        for (double[] point : points) RobotLog.ii("ShotTuning", "FIT SAMPLE " + formatPoint(point));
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
        Telemetry.log("Active model would use", String.format("%.0f", ShotTable.velocityFor(robot.turret.distanceToGoal())));
        Telemetry.log("Aligned / vision", robot.turret.aligned() + " / " + robot.turret.visionLocked());
        Telemetry.log("Turret", robot.turret.status());
        Telemetry.log("Recorded points", points.size());
        Telemetry.log("Sample status", recordNote);
        Telemetry.log("Regression", fitNote);
        Telemetry.log("Fit controls (G2)", "START record | D-pad left undo | right apply fit");
        Telemetry.log("Active model", ShooterConfig.USE_LINEAR_REGRESSION ? "LINEAR REGRESSION" : "SHOT TABLE");
        if (fit != null) {
            Telemetry.log("Fit quality", String.format(Locale.US, "R^2 %.4f | RMSE %.1f | max error %.1f ticks/s",
                    fit.rSquared, fit.rmse, fit.maxError));
            Telemetry.log("Measured range (in)", String.format(Locale.US, "%.1f to %.1f (clamped outside)",
                    fit.minDistance, fit.maxDistance));
            Telemetry.log("Fit would use (ticks/s)", fit.velocityFor(robot.turret.distanceToGoal()));
            if (fit.count < 4) Telemetry.log("Fit reminder", "Use 4-6 different distances; two points always fit perfectly");
        }
        for (int i = Math.max(0, points.size() - 8); i < points.size(); i++) Telemetry.log(formatPoint(points.get(i)));
        PidTelemetry.log(robot);
    }

    @Override
    public void end() {
        robot.stopAll();
        drive.stop();
    }
}
