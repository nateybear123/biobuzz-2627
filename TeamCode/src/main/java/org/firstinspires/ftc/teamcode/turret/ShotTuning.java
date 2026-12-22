package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.VisionConfig;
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
 * One controller (gamepad1). Sticks drive/turn; both stick clicks reset heading, BACK start-pose reset.
 * D-pad up/down velocity +-50 (hold LB: +-10), RB flywheel on/off, X intake on/off, B intake reverse,
 * Y switch CELL, A flower pulley down/up. Hold RT to shoot (blocker opens and intake
 * feeds once aimed and at speed); hold LT to force it open. START records a point, D-pad left
 * undoes, D-pad right applies the fit. Hold LB: D-pad left/right jog the turret instead.
 * Left stick click alone confirms barrel forward if there is no valid sensor zero.
 */
@NextTeleop(name = "Shot Tuning", group = "Turret tests")
public class ShotTuning extends NextOpMode {
    private static final double STEP = 50;
    /** Hold LB with D-pad up/down for fine adjustment. */
    private static final double FINE_STEP = 10;
    private final QualRobot robot;
    private final DriveAim drive;
    private final List<double[]> points = new ArrayList<>();
    private ShotRegression.Fit fit;
    private String fitNote = "Record successful shots at 4-6 different distances";
    private String recordNote = "START records a speed YOU have verified scores";
    private final ShotGate gate = new ShotGate();
    private double velocity = 1500;
    private boolean spinning, lastStart;
    private boolean intakeOn, intakeReverse;
    private boolean lastUp, lastDown, lastLeft, lastRight, lastR1, lastSquare, lastCircle, lastOptions;

    /**
     * True: this OpMode tunes only the FAR CELL line (see ShotTuningFar). It starts on the FAR CELL,
     * records points only while the FAR CELL is targeted and always applies the fit to the FAR line.
     * False: whichever CELL is targeted.
     */
    protected boolean farOnly() { return false; }

    public ShotTuning(QualRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        SlothboardTelemetry.install();
        this.robot = robot;
        robot.initialize(hardwareMap);
        drive = new DriveAim(hardwareMap);
    }

    @Override
    public void disabledPeriodic() {
        drive.initLoop(gamepad1, robot.turret);
        if (gamepad1.start && !lastStart) robot.turret.startHoming(); // Before the match only.
        lastStart = gamepad1.start;
        lastOptions = gamepad1.start; // START held through PLAY must not record a point.
        robot.turret.initLoop(gamepad1.back);
        if (gamepad1.left_stick_button && !gamepad1.right_stick_button) robot.turret.confirmForwardZero();
        Telemetry.log("Alliance", AimConfig.BLUE_ALLIANCE ? "BLUE" : "RED");
        Telemetry.log("Pose", drive.poseSource());
        if (drive.error() != null) Telemetry.log("Drive", drive.error());
        logControls(true);
    }

    @Override
    public void start() {
        robot.pollenBlocker.setOpen(false);
        robot.flowerIntakePulley.setDown(false);
        new CommandGamepad(gamepad1).a().onTrue(robot.flowerIntakePulley.toggle());
        if (!robot.turret.homed() && !robot.turret.homing() && robot.turret.hasHomeSwitch()) robot.turret.startHoming();
        CommandGamepad driver = new CommandGamepad(gamepad1);
        driver.y().onTrue(robot.turret.switchTarget());
        if (farOnly()) robot.turret.tracker().select(false, System.nanoTime() / 1e9);
    }

    /** Rising edge: true only on the loop a button is first pressed. */
    private static boolean pressed(boolean now, boolean last) { return now && !last; }

    /** Single-controller buttons, read with edge detection so L1 can shift the D-pad. */
    private void handleButtons() {
        boolean shift = gamepad1.left_bumper;
        double step = shift ? FINE_STEP : STEP;
        if (pressed(gamepad1.dpad_up, lastUp)) velocity += step;
        if (pressed(gamepad1.dpad_down, lastDown)) velocity = Math.max(0, velocity - step);
        if (!shift && pressed(gamepad1.dpad_left, lastLeft)) undo();
        if (!shift && pressed(gamepad1.dpad_right, lastRight)) applyFit();
        if (pressed(gamepad1.right_bumper, lastR1)) {
            spinning = !spinning;
            if (!spinning) robot.flywheel.stopImmediately();
        }
        if (pressed(gamepad1.x, lastSquare)) {
            intakeOn = !intakeOn;
            intakeReverse = false;
        }
        if (pressed(gamepad1.b, lastCircle)) {
            intakeReverse = !intakeReverse;
            intakeOn = false;
        }
        if (pressed(gamepad1.start, lastOptions)) record();
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastR1 = gamepad1.right_bumper;
        lastSquare = gamepad1.x;
        lastCircle = gamepad1.b;
        lastOptions = gamepad1.start;
    }

    private void record() {
        double distance = robot.turret.distanceToGoal();
        if (!Double.isFinite(distance) || distance <= 0 || !Double.isFinite(velocity) || velocity <= 0) {
            recordNote = "Not recorded: need valid distance and positive speed";
            return;
        }
        if (farOnly() && robot.turret.tracker().audienceSelected()) {
            recordNote = "Not recorded: aiming at the AUDIENCE CELL. Press Y for the FAR CELL (it must be the raised one)";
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
        boolean audience = !farOnly() && robot.turret.tracker().audienceSelected();
        if (audience) {
            ShooterConfig.AUDIENCE_REGRESSION_SLOPE = fit.slope;
            ShooterConfig.AUDIENCE_REGRESSION_INTERCEPT = fit.intercept;
            ShooterConfig.AUDIENCE_REGRESSION_MIN_DISTANCE = fit.minDistance;
            ShooterConfig.AUDIENCE_REGRESSION_MAX_DISTANCE = fit.maxDistance;
        } else {
            ShooterConfig.REGRESSION_SLOPE = fit.slope;
            ShooterConfig.REGRESSION_INTERCEPT = fit.intercept;
            ShooterConfig.REGRESSION_MIN_DISTANCE = fit.minDistance;
            ShooterConfig.REGRESSION_MAX_DISTANCE = fit.maxDistance;
        }
        ShooterConfig.USE_LINEAR_REGRESSION = true;
        String prefix = audience ? "AUDIENCE_REGRESSION_" : "REGRESSION_";
        recordNote = "APPLIED to the " + (audience ? "AUDIENCE" : "FAR") + " CELL line for this app session; copy logged values into ShooterConfig.java";
        RobotLog.ii("ShotTuning", recordNote);
        RobotLog.ii("ShotTuning", prefix + "SLOPE = " + fit.slope + "; " + prefix + "INTERCEPT = " + fit.intercept + ";");
        RobotLog.ii("ShotTuning", prefix + "MIN_DISTANCE = " + fit.minDistance
                + "; " + prefix + "MAX_DISTANCE = " + fit.maxDistance + "; USE_LINEAR_REGRESSION = true;");
        for (double[] point : points) RobotLog.ii("ShotTuning", "FIT SAMPLE " + formatPoint(point));
    }

    @Override
    public void periodic() {
        drive.drive(gamepad1);
        if (gamepad1.left_stick_button && !gamepad1.right_stick_button)
            robot.turret.confirmForwardZero(); // Only if not homed.
        handleButtons();
        boolean shift = gamepad1.left_bumper;
        int jog = !shift || gamepad1.dpad_left == gamepad1.dpad_right ? 0 : gamepad1.dpad_left ? 1 : -1;
        drive.aim(robot.turret, jog * TurretConfig.MANUAL_POWER, false);
        robot.intake.setRunning(intakeOn, intakeReverse);
        if (spinning) robot.flywheel.setTargetVelocity(velocity);
        boolean ready = robot.turret.readyToShoot(robot.flywheel);
        robot.pollenBlocker.setOpen(gate.update(System.nanoTime() / 1e9,
                gamepad1.right_trigger > 0.5, gamepad1.left_trigger > 0.5, ready));
        robot.intake.setFeeding(gate.isOpen());
        Telemetry.log("Ready / blocker", ready + " / " + (gate.isOpen() ? "OPEN" : "closed"));
        // Why the aim is where it is: is the camera steering, is its correction maxed out, is the turret short.
        GoalTracker tracker = robot.turret.tracker();
        double correction = Math.hypot(tracker.correctionX(), tracker.correctionY());
        Telemetry.log("Vision", robot.turret.getMode() + " | "
                + (robot.turret.visionLocked() ? "LOCKED (camera is steering)" : "not locked: " + tracker.lastFrameNote()));
        Telemetry.log("Camera correction (in)", String.format(Locale.US, "%.1f of max %.0f%s", correction,
                VisionConfig.MAX_CORRECTION, correction >= VisionConfig.MAX_CORRECTION - 0.1 ? "  AT LIMIT" : ""));
        Telemetry.log("Aim error (deg)", String.format(Locale.US, "%.1f  (turret short of its target; + = needs to go left)",
                robot.turret.errorDegrees()));
        Telemetry.log("Turret angle / target / power", String.format(Locale.US, "%.1f / %.1f deg / %.2f  (barrel forward = 0)",
                robot.turret.angleDegrees(), robot.turret.targetDegrees(), robot.turret.motorPower()));
        Telemetry.log("Robot coordinates", drive.poseCoordinates() + " | " + drive.poseSource());

        Telemetry.log("Distance (in)", String.format("%.1f", robot.turret.distanceToGoal()));
        Telemetry.log("Velocity set (ticks/s)", velocity);
        Telemetry.log("Velocity actual", String.format("%.0f", robot.flywheel.getCurrentVelocity()));
        Telemetry.log("Battery (V, flywheel compensated)", String.format("%.2f", robot.flywheel.getBatteryVoltage()));
        if (farOnly()) Telemetry.log("Regression for", "FAR CELL line only | aiming at " + robot.turret.targetName()
                + (robot.turret.tracker().audienceSelected() ? " - press Y, START will not record" : ""));
        else Telemetry.log("Regression for", robot.turret.targetName()
                + " CELL (apply fit writes this one; record each CELL separately)");
        Telemetry.log("Active model would use", String.format("%.0f", ShotTable.velocityFor(robot.turret.distanceToGoal(), robot.turret.tracker().audienceSelected())));
        Telemetry.log("Aligned / vision", robot.turret.aligned() + " / " + robot.turret.visionLocked());
        Telemetry.log("Turret", robot.turret.status());
        Telemetry.log("Recorded points", points.size());
        Telemetry.log("Sample status", recordNote);
        Telemetry.log("Regression", fitNote);
        logControls(false);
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

    private void logControls(boolean init) {
        if (init) {
            Telemetry.log("INIT alliance", "D-pad left RED / right BLUE");
            Telemetry.log("INIT pose", "X: use START pose (only when robot is there)");
            Telemetry.log("INIT turret", "START: re-zero/home | BACK: cancel");
            Telemetry.log("INIT zero fallback", "Left stick click: confirm barrel forward if no valid sensor zero");
            Telemetry.log("After PLAY", "Everything on gamepad1");
            return;
        }
        Telemetry.log("Drive", "Left stick drive | right stick turn | both stick clicks heading | BACK start pose");
        Telemetry.log("Flywheel", "RB on/off | D-pad up/down +/-50 | hold LB for +/-10 ticks/s");
        Telemetry.log("Shoot (hold)", "RT shoot when ready | LT force feed (no spin-up)");
        Telemetry.log("Intake / ramp", "X on/off | B reverse | A ramp");
        Telemetry.log("Turret", "Y switch CELL | hold LB + D-pad left/right jog");
        Telemetry.log("Regression", "START record | D-pad left undo | D-pad right apply fit");
    }

    @Override
    public void end() {
        robot.stopAll();
        drive.stop();
    }
}
