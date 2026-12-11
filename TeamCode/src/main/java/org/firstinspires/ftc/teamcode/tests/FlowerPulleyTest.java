package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * Flower intake pulley calibration: find the real IntakeConfig FLOWER_UP_POSITION and FLOWER_DOWN_POSITION.
 * The servo does not move until a button is pressed after PLAY.
 *
 * Gamepad1: D-pad up/down +/-0.01, bumpers +/-0.05, A = DOWN, Y = UP,
 * B = 0.5, BACK = reverse direction.
 */
@TeleOp(name = "Flower Pulley Test", group = "Tests")
public class FlowerPulleyTest extends OpMode {
    // Measured; keep in sync with FlowerIntakePulley.
    private static final double UP = 0.16;
    private static final double DOWN = 0.56;
    private Servo servo;
    private double position = 0.5;
    private boolean commanded;
    private boolean lastUp, lastDown, lastLb, lastRb, lastBack;

    @Override public void init() {
        servo = hardwareMap.tryGet(Servo.class, "flowerIntakePulley");
    }

    @Override public void init_loop() {
        telemetry.addData("flowerIntakePulley", servo != null ? "Found" : "NOT FOUND in Robot Configuration");
    }

    @Override public void loop() {
        if (servo == null) {
            telemetry.addData("flowerIntakePulley", "NOT FOUND in Robot Configuration");
            return;
        }

        double step = 0;
        if (gamepad1.dpad_up && !lastUp) step += 0.01;
        if (gamepad1.dpad_down && !lastDown) step -= 0.01;
        if (gamepad1.right_bumper && !lastRb) step += 0.05;
        if (gamepad1.left_bumper && !lastLb) step -= 0.05;

        boolean move = step != 0;
        position += step;
        if (gamepad1.a) { position = DOWN; move = true; }
        if (gamepad1.y) { position = UP; move = true; }
        if (gamepad1.b) { position = 0.5; move = true; }
        if (gamepad1.back && !lastBack) {
            servo.setDirection(servo.getDirection() == Servo.Direction.FORWARD
                    ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        }
        position = Range.clip(position, 0.0, 1.0);
        if (move) commanded = true;
        if (commanded) servo.setPosition(position);

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLb = gamepad1.left_bumper;
        lastRb = gamepad1.right_bumper;
        lastBack = gamepad1.back;

        telemetry.addData("Position", commanded ? String.format("%.2f", position) : "Not sent (press a button)");
        telemetry.addData("Direction", servo.getDirection());
        telemetry.addData("Up / down", "%.2f / %.2f", UP, DOWN);
        telemetry.addData("Controls", "D-pad U/D +/-0.01, bumpers +/-0.05, A down, Y up, B 0.5, BACK reverse");
    }
}
