package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.TurretAbsoluteConfig;
import org.firstinspires.ftc.teamcode.config.TurretBenchConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

/**
 * Find the turret's cable limits on the robot. The turret holds exactly the target angle: a PI
 * controller (TurretConfig.KP and KS plus TurretBenchConfig.HOLD_KI) keeps pushing until the
 * actual angle matches, instead of stopping a few degrees short against friction.
 *
 * Start with the barrel pointing forward: the absolute encoder only reads correctly within
 * +/- (TurretAbsoluteConfig.repeatDegrees() / 2) of forward at INIT.
 * Power is still capped by TurretConfig.MAX_POWER and the current MIN/MAX_ANGLE_DEG soft limits.
 *
 * gamepad1:
 *   Bumpers: target -/+ TARGET_STEP_DEG (right = counterclockwise). D-pad up/down: +/- FINE_STEP_DEG.
 *   A: go home (0 = forward). Right stick X: jog; the target follows where you let go.
 *   B: limp on/off (no power, motor coasts, turn it by hand and read the angle).
 *   X: record the current angle as the CLOCKWISE limit. Y: record it as the COUNTERCLOCKWISE limit.
 *   START: put the recorded limits (minus LIMIT_MARGIN_DEG) into TurretConfig for this session.
 *   BACK (in INIT or running): "the barrel is pointing forward right now". Sets the zero here and
 *   recalibrates TurretAbsoluteConfig.FORWARD_DEG from the absolute encoder, for this session.
 *   Send the new FORWARD_DEG to be saved in the code.
 */
@TeleOp(name = "Turret Limits", group = "Turret tests")
public final class TurretLimits extends OpMode {
    private TurretAxis axis;
    private DcMotorEx motor;
    private final TurretHold hold = new TurretHold();
    private double target = 0, lastTime = Double.NaN;
    private double cwLimit = Double.NaN, ccwLimit = Double.NaN;
    private boolean limp, jogging;
    private boolean lastRb, lastLb, lastUp, lastDown, lastA, lastB, lastX, lastY, lastStart, lastBack;
    private String message = "";

    private static double now() { return System.nanoTime() / 1e9; }

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        axis = new TurretAxis(hardwareMap); // Zeroes from the absolute encoder, no motion.
        motor = hardwareMap.get(DcMotorEx.class, "turret");
    }

    @Override
    public void init_loop() {
        axis.stop();
        if (press(gamepad1.back, lastBack)) setForwardHere();
        lastBack = gamepad1.back;
        telemetry.addLine("Point the barrel exactly forward and press BACK, then PLAY; the turret will hold 0.");
        if (!message.isEmpty()) telemetry.addData("Last", message);
        status();
        telemetry.update();
    }

    @Override
    public void start() {
        target = axis.homed() ? 0 : Double.NaN;
        hold.reset();
    }

    @Override
    public void loop() {
        double now = now();
        double dt = Double.isFinite(lastTime) ? Math.min(0.1, now - lastTime) : 0;
        lastTime = now;
        double actual = axis.homed() ? Math.toDegrees(axis.angle()) : Double.NaN;

        // ---- Buttons
        if (press(gamepad1.right_bumper, lastRb)) step(TurretBenchConfig.TARGET_STEP_DEG, actual);
        if (press(gamepad1.left_bumper, lastLb)) step(-TurretBenchConfig.TARGET_STEP_DEG, actual);
        if (press(gamepad1.dpad_up, lastUp)) step(TurretBenchConfig.FINE_STEP_DEG, actual);
        if (press(gamepad1.dpad_down, lastDown)) step(-TurretBenchConfig.FINE_STEP_DEG, actual);
        if (press(gamepad1.a, lastA)) { setLimp(false); setTarget(0); message = "Going home (0)"; }
        if (press(gamepad1.b, lastB)) { setLimp(!limp); setTarget(actual); message = limp ? "LIMP: turn it by hand" : "Holding here"; }
        if (press(gamepad1.x, lastX) && Double.isFinite(actual)) { cwLimit = actual; message = String.format("Clockwise limit recorded: %.1f", actual); }
        if (press(gamepad1.y, lastY) && Double.isFinite(actual)) { ccwLimit = actual; message = String.format("Counterclockwise limit recorded: %.1f", actual); }
        if (press(gamepad1.start, lastStart)) applyLimits();
        if (press(gamepad1.back, lastBack)) {
            setLimp(false);
            setForwardHere();
            actual = axis.homed() ? Math.toDegrees(axis.angle()) : Double.NaN;
            setTarget(0);
        }
        lastRb = gamepad1.right_bumper; lastLb = gamepad1.left_bumper;
        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
        lastA = gamepad1.a; lastB = gamepad1.b; lastX = gamepad1.x; lastY = gamepad1.y;
        lastStart = gamepad1.start; lastBack = gamepad1.back;

        // ---- Motion
        double stick = Math.abs(gamepad1.right_stick_x) > 0.05 ? -gamepad1.right_stick_x : 0;
        double power = 0, error = Double.NaN;
        if (limp) {
            axis.stop();
        } else if (stick != 0) {
            jogging = true;
            setLimp(false);
            axis.manual(stick * TurretConfig.MANUAL_POWER);
            power = axis.power();
        } else {
            if (jogging) { jogging = false; setTarget(actual); } // Hold where the stick let go.
            error = Math.toRadians(hold.update(axis, target, dt));
            power = axis.power();
        }

        // ---- Telemetry
        double err = Math.toDegrees(error);
        telemetry.addData("Mode", limp ? "LIMP (B)" : stick != 0 ? "JOG" : Double.isFinite(err)
                && Math.abs(err) <= TurretBenchConfig.ON_TARGET_DEG ? "ON TARGET" : "Moving to target");
        telemetry.addData("Target (deg)", "%.1f", target);
        telemetry.addData("Actual (deg)", "%.1f", actual);
        telemetry.addData("Error (deg)", "%.2f", err);
        telemetry.addData("Power", "%.3f  (MAX_POWER %.2f)", power, TurretConfig.MAX_POWER);
        telemetry.addLine();
        telemetry.addData("Recorded clockwise limit (X)", "%.1f", cwLimit);
        telemetry.addData("Recorded counterclockwise limit (Y)", "%.1f", ccwLimit);
        telemetry.addData("Suggested MIN_ANGLE_DEG / MAX_ANGLE_DEG", "%.0f / %.0f", suggestedMin(), suggestedMax());
        telemetry.addData("Current soft limits", "%.0f / %.0f", TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG);
        if (Double.isFinite(actual) && (actual <= TurretConfig.MIN_ANGLE_DEG + 0.5 || actual >= TurretConfig.MAX_ANGLE_DEG - 0.5))
            telemetry.addLine("AT A SOFT LIMIT: it will not go further this way");
        telemetry.addLine();
        status();
        if (!message.isEmpty()) telemetry.addData("Last", message);
        telemetry.addLine("Bumpers +/-" + fmt(TurretBenchConfig.TARGET_STEP_DEG) + " | D-pad +/-" + fmt(TurretBenchConfig.FINE_STEP_DEG)
                + " | A home | stick jog | B limp | X cw limit | Y ccw limit | START apply | BACK = barrel is forward now");
        telemetry.update();
    }

    private static boolean press(boolean now, boolean last) { return now && !last; }

    /** The barrel points forward now: zero here, and teach the absolute encoder this is forward. */
    private void setForwardHere() {
        axis.stop();
        if (axis.absoluteConnected()) {
            double old = TurretAbsoluteConfig.FORWARD_DEG;
            TurretAbsoluteConfig.FORWARD_DEG = Math.round(axis.absoluteDegrees() * 1000) / 1000.0;
            axis.zeroFromAbsolute();
            message = String.format("Forward set. FORWARD_DEG %.3f -> %.3f (this session; send it to save in the code)",
                    old, TurretAbsoluteConfig.FORWARD_DEG);
        } else {
            axis.confirmForwardZero();
            message = "Forward set by hand (no absolute encoder found)";
        }
    }

    private static String fmt(double v) { return String.format("%.0f", v); }

    /** Steps from the current target (or from where the turret is, after jogging or limp). */
    private void step(double deg, double actual) {
        setLimp(false);
        double from = Double.isFinite(target) ? target : actual;
        setTarget(from + deg);
        message = String.format("Target %.1f", target);
    }

    private void setTarget(double deg) {
        if (!Double.isFinite(deg)) return;
        target = deg;
        hold.reset();
    }

    private void setLimp(boolean value) {
        if (limp == value) return;
        limp = value;
        motor.setZeroPowerBehavior(limp ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
        hold.reset();
    }

    private double suggestedMin() { return cwLimit + TurretBenchConfig.LIMIT_MARGIN_DEG; }
    private double suggestedMax() { return ccwLimit - TurretBenchConfig.LIMIT_MARGIN_DEG; }

    private void applyLimits() {
        double min = suggestedMin(), max = suggestedMax();
        if (!Double.isFinite(min) || !Double.isFinite(max) || min > 0 || max < 0) {
            message = "Record both limits first (X clockwise, must be below 0; Y counterclockwise, above 0)";
            return;
        }
        TurretConfig.MIN_ANGLE_DEG = Math.floor(min);
        TurretConfig.MAX_ANGLE_DEG = Math.ceil(max);
        message = String.format("Applied %.0f / %.0f for this session; send them to be saved in the code",
                TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG);
    }

    private void status() {
        telemetry.addData("Turret", axis.status());
        telemetry.addData("Absolute encoder angle (deg)", "%.1f", Math.toDegrees(axis.absoluteAngle()));
        double actual = axis.homed() ? Math.toDegrees(axis.angle()) : Double.NaN;
        // The absolute encoder repeats every repeatDegrees() of turret travel, so compare only near forward.
        double half = TurretAbsoluteConfig.repeatDegrees() / 2;
        if (Double.isFinite(actual) && Math.abs(actual) < half - 5)
            telemetry.addData("Motor encoder vs absolute (deg)", "%.1f  (should stay near 0; growing = slipping)",
                    actual - Math.toDegrees(axis.absoluteAngle()));
        else telemetry.addData("Motor encoder vs absolute", "only checked within +/-%.0f of forward", half - 5);
        telemetry.addData("Ticks", axis.ticks());
        telemetry.addData("FORWARD_DEG (abs reading at forward)", "%.3f   raw abs now %.3f",
                TurretAbsoluteConfig.FORWARD_DEG, axis.absoluteDegrees());
    }

    @Override
    public void stop() {
        if (motor != null) motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (axis != null) axis.stop();
    }
}
