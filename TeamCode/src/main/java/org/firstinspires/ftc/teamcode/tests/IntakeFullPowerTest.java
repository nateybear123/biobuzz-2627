package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Runs ONLY the "intake" motor at full power with no other code involved, and shows what the hub
 * is actually doing. Hold A to run; release to stop.
 */
@TeleOp(name = "Intake Full Power Test", group = "Tests")
public class IntakeFullPowerTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, "intake");
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        waitForStart();
        while (opModeIsActive()) {
            motor.setPower(gamepad1.a ? 1.0 : 0.0);
            telemetry.addLine("Hold A = full power");
            telemetry.addData("Mode", motor.getMode());
            telemetry.addData("Power read back", "%.2f", motor.getPower());
            telemetry.addData("Current (A)", "%.2f", motor.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Battery (V)", "%.2f", battery.getVoltage());
            telemetry.addData("Port", motor.getPortNumber());
            telemetry.update();
        }
    }
}
