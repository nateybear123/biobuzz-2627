package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.turret.TurretAxis;

/**
 * Runs ONLY the turret motor at a plain power (no aiming, no camera, no odometry) to check that it
 * moves and the encoders count. Hold D-pad left (counterclockwise) or right (clockwise) to run;
 * D-pad up/down change power by 0.05. Soft cable limits apply once the turret has a zero.
 *
 * Without a zero (absolute encoder not calibrated/connected) it will not move unless LB is also
 * held: then there are NO cable limits, so watch the wires and keep moves short.
 */
@TeleOp(name = "Turret Power Test", group = "Tests")
public class TurretPowerTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        TurretAxis axis = new TurretAxis(hardwareMap);
        double power = 0.2;
        boolean lastUp = false, lastDown = false;

        telemetry.addLine("Hold D-pad left/right to run | D-pad up/down power +/-0.05");
        telemetry.addData("Zero", axis.homed() ? "OK (soft limits on)" : "NONE: hold LB to run with NO limits");
        telemetry.update();
        waitForStart();
        int startTicks = axis.ticks();
        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !lastUp) power = Math.min(1.0, power + 0.05);
            if (gamepad1.dpad_down && !lastDown) power = Math.max(0.0, power - 0.05);
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            int direction = gamepad1.dpad_left == gamepad1.dpad_right ? 0 : gamepad1.dpad_left ? 1 : -1;
            if (axis.homed()) axis.manual(direction * power);
            else if (gamepad1.left_bumper) axis.benchPower(direction * power);
            else axis.stop();

            telemetry.addLine("Hold D-pad left (CCW) / right (CW) | D-pad up/down power +/-0.05");
            if (!axis.homed()) telemetry.addLine("NO ZERO: hold LB too to run WITHOUT cable limits");
            telemetry.addData("Power set / sent", "%.2f / %.2f (capped at MAX_POWER %.2f)",
                    power, axis.power(), TurretConfig.MAX_POWER);
            telemetry.addData("Status", axis.status());
            telemetry.addData("Motor encoder (ticks)", axis.ticks());
            telemetry.addData("Ticks moved since PLAY", axis.ticks() - startTicks);
            telemetry.addData("Turret angle (deg)", axis.homed()
                    ? String.format("%.1f (limits %.0f to %.0f)", Math.toDegrees(axis.angle()),
                    TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG) : "no zero");
            telemetry.addData("Absolute encoder", axis.absoluteConnected()
                    ? String.format("%.3f V, %.1f deg", axis.absoluteVolts(), axis.absoluteDegrees())
                    : "not found (\"turretAbs\")");
            telemetry.update();
        }
        axis.stop();
    }
}
