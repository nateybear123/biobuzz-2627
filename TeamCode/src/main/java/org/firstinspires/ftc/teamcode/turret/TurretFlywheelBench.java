package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.TurretAbsoluteConfig;
import org.firstinspires.ftc.teamcode.config.TurretBenchConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;

/**
 * Bench test for a turret + flywheel off the robot. Only the "turret" motor, optional "turretAbs"
 * absolute encoder (analog port), optional "turretHome" switch and the "flywheel" motor are used;
 * nothing else needs to be in the Robot Configuration.
 * Telemetry and graphs also go to Slothboard; tune in the Turret, Shooter and Turret Bench groups.
 *
 * gamepad1:
 *   Right stick X   spin the turret (power = stick * TurretConfig.MANUAL_POWER, capped at MAX_POWER).
 *                   Until homed and calibrated there are NO soft limits: watch the cables.
 *   A               HOLD ANGLE on/off: closed loop to TurretBenchConfig.TARGET_DEG (needs home + limits).
 *   Bumpers         target -/+ TARGET_STEP_DEG.  Moving the stick leaves HOLD ANGLE.
 *   START           re-read the absolute encoder, or home on the limit switch if there is none.
 *   BACK            "turret is pointing forward now": sets zero and, with an absolute encoder,
 *                   stores its reading in TurretAbsoluteConfig.FORWARD_DEG (copy it into the code).
 *
 * Absolute encoder calibration: turn the turret at least a quarter turn and copy "abs turns per
 * turret turn" into ENCODER_TURNS_PER_TURRET_TURN, then point the turret forward and press BACK.
 *   Y               flywheel on/off.  D-pad up/down: flywheel speed +/- FLYWHEEL_STEP.
 *   B               stop turret and flywheel.
 */
@TeleOp(name = "Turret + Flywheel Bench", group = "Turret tests")
public class TurretFlywheelBench extends OpMode {
    /** False in {@link TurretBench}: the flywheel is not touched and need not be configured. */
    protected boolean useFlywheel() { return true; }

    private TurretAxis axis;
    private Flywheel flywheel;
    private String flywheelError;
    private boolean hold, flywheelOn;
    private double velocity;
    private boolean lastA, lastY, lastUp, lastDown, lastLb, lastRb, lastStart, lastBack;
    // Absolute encoder ratio measurement: encoder degrees travelled (unwrapped) against motor ticks.
    private double absTravelDeg, lastAbsDeg = Double.NaN;
    private int ratioStartTicks;
    private boolean benchLimits;

    private static double now() { return System.nanoTime() / 1e9; }

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        axis = new TurretAxis(hardwareMap);
        if (useFlywheel()) try {
            flywheel = new Flywheel();
            flywheel.initialize(hardwareMap);
        } catch (RuntimeException e) {
            flywheel = null;
            flywheelError = "Flywheel not found (name it 'flywheel'): " + e.getMessage();
        }
        velocity = TurretBenchConfig.FLYWHEEL_START_VELOCITY;
        ratioStartTicks = axis.ticks();
        benchLimits = Double.isNaN(TurretConfig.MIN_ANGLE_DEG) && Double.isNaN(TurretConfig.MAX_ANGLE_DEG);
        applyBenchLimits();
    }

    /** Real limits not measured yet: stand in the bench ones, live-editable in Turret Bench. */
    private void applyBenchLimits() {
        if (!benchLimits) return;
        TurretConfig.MIN_ANGLE_DEG = TurretBenchConfig.BENCH_MIN_ANGLE_DEG;
        TurretConfig.MAX_ANGLE_DEG = TurretBenchConfig.BENCH_MAX_ANGLE_DEG;
    }

    /** BACK: the turret is pointing forward. Also records the absolute encoder's forward reading. */
    private void setForward() {
        if (axis.absoluteConnected()) TurretAbsoluteConfig.FORWARD_DEG = axis.absoluteDegrees();
        if (!axis.zeroFromAbsolute()) axis.confirmForwardZero();
    }

    private void absoluteTelemetry() {
        if (!axis.absoluteConnected()) {
            telemetry.addData("Absolute encoder", "not found (analog port, name it 'turretAbs')");
            return;
        }
        double deg = axis.absoluteDegrees();
        if (Double.isFinite(lastAbsDeg)) {
            double step = deg - lastAbsDeg;
            if (step > 180) step -= 360;
            if (step < -180) step += 360;
            absTravelDeg += step;
        }
        lastAbsDeg = deg;
        double turretTurns = (axis.ticks() - ratioStartTicks) / TurretConfig.TICKS_PER_TURN;
        telemetry.addData("abs encoder (volts / deg)", "%.3f / %.1f", axis.absoluteVolts(), deg);
        telemetry.addData("abs turns per turret turn", Math.abs(turretTurns) < 0.25
                ? "turn the turret 1/4 turn or more" : String.format("%.4f", absTravelDeg / 360 / turretTurns));
        telemetry.addData("abs calibrated (ratio / forward deg)", "%s (%.4f / %.1f)", TurretAbsoluteConfig.calibrated(),
                TurretAbsoluteConfig.ENCODER_TURNS_PER_TURRET_TURN, TurretAbsoluteConfig.FORWARD_DEG);
        if (axis.hasAbsolute()) telemetry.addData("turret angle from abs (deg)", "%.1f (repeats every %.0f)",
                Math.toDegrees(axis.absoluteAngle()), TurretAbsoluteConfig.repeatDegrees());
    }

    @Override
    public void init_loop() {
        applyBenchLimits();
        if (gamepad1.start && !lastStart) axis.startHoming(now());
        lastStart = gamepad1.start;
        if (axis.homingActive() && !gamepad1.b) axis.updateHoming(now());
        else { axis.cancelHoming(); axis.stop(); }
        if (gamepad1.back && !lastBack) setForward();
        lastBack = gamepad1.back;
        telemetry.addData("Turret", axis.status());
        telemetry.addData("Homed / calibrated / switch", "%s / %s / %s",
                axis.homed(), TurretConfig.calibrated(), axis.hasHomeSwitch());
        absoluteTelemetry();
        if (flywheelError != null) telemetry.addData("Flywheel", flywheelError);
        telemetry.addLine("START = home / re-read absolute, BACK = turret is pointing forward. Then press PLAY.");
        telemetry.update();
    }

    @Override
    public void start() {
        lastA = gamepad1.a;
        lastY = gamepad1.y;
    }

    @Override
    public void loop() {
        double now = now();
        applyBenchLimits();
        // ---------------- Turret
        if (gamepad1.start && !lastStart) { hold = false; axis.startHoming(now); }
        lastStart = gamepad1.start;
        if (gamepad1.back && !lastBack) { hold = false; setForward(); }
        lastBack = gamepad1.back;
        if (gamepad1.a && !lastA) hold = !hold;
        lastA = gamepad1.a;
        if (gamepad1.right_bumper && !lastRb) TurretBenchConfig.TARGET_DEG += TurretBenchConfig.TARGET_STEP_DEG;
        if (gamepad1.left_bumper && !lastLb) TurretBenchConfig.TARGET_DEG -= TurretBenchConfig.TARGET_STEP_DEG;
        lastRb = gamepad1.right_bumper;
        lastLb = gamepad1.left_bumper;

        double stick = Math.abs(gamepad1.right_stick_x) > 0.05 ? -gamepad1.right_stick_x : 0; // right = clockwise
        if (stick != 0) hold = false;

        if (gamepad1.b) {
            hold = false;
            axis.cancelHoming();
            axis.stop();
        } else if (axis.homingActive()) {
            axis.updateHoming(now);
        } else if (hold) {
            axis.aim(Math.toRadians(TurretBenchConfig.TARGET_DEG), 0);
        } else {
            axis.benchPower(stick * TurretConfig.MANUAL_POWER);
        }

        // ---------------- Flywheel
        if (flywheel != null) {
            if (gamepad1.y && !lastY) flywheelOn = !flywheelOn;
            if (gamepad1.dpad_up && !lastUp) velocity = Math.min(TurretBenchConfig.FLYWHEEL_MAX_VELOCITY, velocity + TurretBenchConfig.FLYWHEEL_STEP);
            if (gamepad1.dpad_down && !lastDown) velocity = Math.max(0, velocity - TurretBenchConfig.FLYWHEEL_STEP);
            if (gamepad1.b) flywheelOn = false;
            if (flywheelOn) flywheel.setTargetVelocity(velocity);
            else if (flywheel.getGoalVelocity() != 0) flywheel.stopImmediately();
            flywheel.periodic(); // Plain OpMode: nothing else calls the mechanism update.
        }
        lastY = gamepad1.y;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // ---------------- Telemetry (DS + Slothboard; numeric values graph on Slothboard)
        double angle = axis.homed() ? Math.toDegrees(axis.angle()) : Double.NaN;
        double error = Math.toDegrees(axis.lastError());
        telemetry.addData("Turret mode", gamepad1.b ? "STOPPED" : axis.homingActive() ? "HOMING"
                : hold ? "HOLD ANGLE" : "MANUAL (right stick)");
        telemetry.addData("Turret status", axis.status());
        telemetry.addData("turret target (deg)", "%.1f", hold ? TurretBenchConfig.TARGET_DEG : Double.NaN);
        telemetry.addData("turret actual (deg)", "%.1f", angle);
        telemetry.addData("turret error (deg)", "%.2f", hold ? error : Double.NaN);
        telemetry.addData("turret power", "%.3f", axis.power());
        telemetry.addData("turret ticks", axis.ticks());
        telemetry.addData("soft limits (deg)", "%.0f to %.0f%s", TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG,
                benchLimits ? " (bench only)" : "");
        telemetry.addData("turret turns since zero", "%.3f",
                axis.homed() ? Math.toDegrees(axis.angle()) / 360.0 : Double.NaN);
        absoluteTelemetry();
        if (flywheel != null) {
            double target = flywheel.getGoalVelocity(), actual = flywheel.getCurrentVelocity();
            telemetry.addData("Flywheel", flywheelOn ? "ON" : "off");
            telemetry.addData("flywheel set speed", "%.0f", velocity);
            telemetry.addData("flywheel target", "%.0f", target);
            telemetry.addData("flywheel actual", "%.0f", actual);
            telemetry.addData("flywheel error", "%.0f", target - actual);
            telemetry.addData("At speed", flywheelOn && flywheel.isAtSpeed());
        } else if (useFlywheel()) {
            telemetry.addData("Flywheel", flywheelError);
        }
        telemetry.addLine(useFlywheel()
                ? "Stick spin | A hold angle | bumpers target | Y flywheel | D-pad speed | B stop"
                : "Stick spin | A hold angle | bumpers target | START home | BACK zero | B stop");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (axis != null) axis.stop();
        if (benchLimits) { // Never leave bench limits behind for the robot OpModes.
            TurretConfig.MIN_ANGLE_DEG = Double.NaN;
            TurretConfig.MAX_ANGLE_DEG = Double.NaN;
        }
        if (flywheel != null) flywheel.stopImmediately();
    }
}
