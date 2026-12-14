package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.TurretAbsoluteConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

/**
 * Drive the turret to home and to each end of its travel (TurretConfig MIN/MAX_ANGLE_DEG, which
 * already include the cable safety margin), to check the limits and the cables.
 *
 * gamepad1: A home (0) | Y max (counterclockwise end) | X min (clockwise end) | B stop |
 * BACK = the barrel is pointing forward right now (re-zero; works in INIT too).
 */
@TeleOp(name = "Turret Travel Test", group = "Turret tests")
public final class TurretTravel extends OpMode {
    private TurretAxis axis;
    private final TurretHold hold = new TurretHold();
    private double target = Double.NaN, lastTime = Double.NaN;
    private String goal = "Stopped", message = "";
    private boolean lastBack;

    private static double now() { return System.nanoTime() / 1e9; }

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        axis = new TurretAxis(hardwareMap); // Zeroes from the absolute encoder, no motion.
    }

    @Override
    public void init_loop() {
        axis.stop();
        if (gamepad1.back && !lastBack) setForwardHere();
        lastBack = gamepad1.back;
        telemetry.addLine("Nothing moves until you press a button after PLAY.");
        show(Double.NaN);
    }

    @Override
    public void loop() {
        double now = now();
        double dt = Double.isFinite(lastTime) ? Math.min(0.1, now - lastTime) : 0;
        lastTime = now;

        if (gamepad1.a) go(0, "Home");
        if (gamepad1.y) go(TurretConfig.MAX_ANGLE_DEG, "MAX (counterclockwise end)");
        if (gamepad1.x) go(TurretConfig.MIN_ANGLE_DEG, "MIN (clockwise end)");
        if (gamepad1.b) { target = Double.NaN; goal = "Stopped"; }
        if (gamepad1.back && !lastBack) { setForwardHere(); target = Double.NaN; goal = "Stopped"; }
        lastBack = gamepad1.back;

        double error = Double.NaN;
        if (Double.isFinite(target)) error = hold.update(axis, target, dt);
        else axis.stop();
        show(error);
    }

    private void go(double deg, String name) {
        if (target == deg) return;
        target = deg;
        goal = name;
        hold.reset();
    }

    /** The barrel points forward now: zero here, and teach the absolute encoder this is forward. */
    private void setForwardHere() {
        axis.stop();
        if (axis.absoluteConnected()) {
            double old = TurretAbsoluteConfig.FORWARD_DEG;
            TurretAbsoluteConfig.FORWARD_DEG = Math.round(axis.absoluteDegrees() * 1000) / 1000.0;
            axis.zeroFromAbsolute();
            message = String.format("Re-zeroed. FORWARD_DEG %.3f -> %.3f (this session; send it if it changed a lot)",
                    old, TurretAbsoluteConfig.FORWARD_DEG);
        } else {
            axis.confirmForwardZero();
            message = "Re-zeroed by hand (no absolute encoder found)";
        }
    }

    private void show(double error) {
        double actual = axis.homed() ? Math.toDegrees(axis.angle()) : Double.NaN;
        telemetry.addData("Going to", Double.isFinite(target) ? String.format("%s: %.1f", goal, target) : goal);
        telemetry.addData("Actual (deg)", "%.1f", actual);
        telemetry.addData("Error (deg)", "%.2f %s", error, TurretHold.onTarget(error) ? "ON TARGET" : "");
        telemetry.addData("Power", "%.3f  (MAX_POWER %.2f)", axis.power(), TurretConfig.MAX_POWER);
        telemetry.addData("Limits (MIN / MAX)", "%.0f / %.0f", TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG);
        telemetry.addData("Turret", axis.status());
        if (!message.isEmpty()) telemetry.addData("Last", message);
        telemetry.addLine("A home | Y max | X min | B stop | BACK = barrel is forward now (re-zero)");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (axis != null) axis.stop();
    }
}
