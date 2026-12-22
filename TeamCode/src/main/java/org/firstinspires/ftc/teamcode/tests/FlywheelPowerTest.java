package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Runs ONLY the "flywheel" motor at a plain power (no velocity PID, no turret, no other code) and
 * shows what the hub reports. RB starts/stops, D-pad up/down changes power by 0.1 (hold LB: 0.01),
 * B stops. Same direction as the Flywheel subsystem.
 */
@TeleOp(name = "Flywheel Power Test", group = "Tests")
public class FlywheelPowerTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, "flywheel");
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Encoder still counts; just no PID.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        double power = 0.5;
        boolean running = false, lastRb = false, lastUp = false, lastDown = false;

        telemetry.addLine("RB start/stop | D-pad up/down power +/-0.1 (hold LB: 0.01) | B stop");
        telemetry.update();
        waitForStart();
        while (opModeIsActive()) {
            double step = gamepad1.left_bumper ? 0.01 : 0.1;
            if (gamepad1.right_bumper && !lastRb) running = !running;
            if (gamepad1.dpad_up && !lastUp) power = Math.min(1.0, power + step);
            if (gamepad1.dpad_down && !lastDown) power = Math.max(0.0, power - step);
            if (gamepad1.b) running = false;
            lastRb = gamepad1.right_bumper;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            motor.setPower(running ? power : 0.0);

            telemetry.addLine("RB start/stop | D-pad up/down power +/-0.1 (hold LB: 0.01) | B stop");
            telemetry.addData("Running", running);
            telemetry.addData("Power set", "%.2f", power);
            telemetry.addData("Velocity (ticks/s)", "%.0f", motor.getVelocity());
            telemetry.addData("Encoder position", motor.getCurrentPosition());
            telemetry.addData("Current (A)", "%.2f", motor.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Battery (V)", "%.2f", battery.getVoltage());
            telemetry.addData("Port", motor.getPortNumber());
            telemetry.update();
        }
        motor.setPower(0.0);
    }
}
