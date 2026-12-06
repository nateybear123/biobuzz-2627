package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/** Sets every motor in the Robot Configuration to 0.5 power while running. Wheels off the ground! */
@TeleOp(name = "Simple Motor Power", group = "Tests")
public class SimpleMotorPower extends LinearOpMode {
    @Override
    public void runOpMode() {
        for (DcMotor motor : hardwareMap.getAll(DcMotor.class)) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        waitForStart();
        while (opModeIsActive()) {
            for (DcMotor motor : hardwareMap.getAll(DcMotor.class)) {
                motor.setPower(0.5);
            }
        }
    }
}
