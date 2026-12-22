package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.IntakeConfig;

/**
 * Press PLAY: moves both flower pulley servos to their UP positions (IntakeConfig FLOWER_UP_POSITION and
 * FLOWER_2_UP_POSITION; stowed, inside 18 in), waits MOVE_TIME_S for them to get there, then ends by itself.
 * Nothing else moves. After it ends the servos are no longer powered, so they hold only by friction.
 */
@TeleOp(name = "Flower Pulley Up", group = "Tests")
public class FlowerPulleyUp extends LinearOpMode {
    /** Time for the five-turn servo to finish moving, seconds. */
    private static final double MOVE_TIME_S = 2.0;

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.tryGet(Servo.class, "flowerIntakePulley");
        Servo servo2 = IntakeConfig.FLOWER_2_ENABLED ? hardwareMap.tryGet(Servo.class, "flowerIntakePulley2") : null;
        telemetry.addData("flowerIntakePulley", servo != null ? "Found - press PLAY to raise"
                : "NOT FOUND in Robot Configuration");
        telemetry.addData("flowerIntakePulley2", !IntakeConfig.FLOWER_2_ENABLED ? "OFF (FLOWER_2_ENABLED)"
                : servo2 != null ? "Found" : "NOT FOUND in Robot Configuration");
        telemetry.update();
        if (!IntakeConfig.FLOWER_ENABLED) telemetry.addData("DISABLED", "IntakeConfig.FLOWER_ENABLED is false: nothing will move");
        telemetry.update();
        waitForStart();
        if (servo == null || !IntakeConfig.FLOWER_ENABLED) return;

        servo.setPosition(IntakeConfig.FLOWER_UP_POSITION);
        if (servo2 != null) servo2.setPosition(IntakeConfig.FLOWER_2_UP_POSITION);
        double end = getRuntime() + MOVE_TIME_S;
        while (opModeIsActive() && getRuntime() < end) {
            telemetry.addData("Raising to", "%.2f", IntakeConfig.FLOWER_UP_POSITION);
            telemetry.addData("Ends in", "%.1f s", end - getRuntime());
            telemetry.update();
            sleep(50);
        }
        telemetry.addLine("Flower pulley UP - done");
        telemetry.update();
    }
}
