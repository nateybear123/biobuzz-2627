package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * Pollen blocker calibration: find the real TransferConfig BLOCKER_OPEN_POSITION and BLOCKER_CLOSED_POSITION.
 * The servo does not move until a button is pressed after PLAY.
 *
 * Gamepad1: D-pad up/down +/-0.01, bumpers +/-0.05, A = CLOSED, Y = OPEN,
 * B = 0.5, BACK = reverse direction.
 */
@TeleOp(name = "Pollen Blocker Test", group = "Tests")
public class ServoTest extends OpMode {
    // Measured on the robot; copy into PollenBlocker once confirmed.
    private static final double OPEN = 0.10;
    private static final double CLOSED = 0.26;
    private Servo servo;
    private double position = 0.5;
    private boolean commanded;
    private boolean lastUp, lastDown, lastLb, lastRb, lastBack;

    @Override public void init() {
        servo = hardwareMap.tryGet(Servo.class, "pollenBlocker");
    }

    @Override public void init_loop() {
        telemetry.addData("pollenBlocker", servo != null ? "Found" : "NOT FOUND in Robot Configuration");
    }

    @Override public void loop() {
        if (servo == null) {
            telemetry.addData("pollenBlocker", "NOT FOUND in Robot Configuration");
            return;
        }

        double step = 0;
        if (gamepad1.dpad_up && !lastUp) step += 0.01;
        if (gamepad1.dpad_down && !lastDown) step -= 0.01;
        if (gamepad1.right_bumper && !lastRb) step += 0.05;
        if (gamepad1.left_bumper && !lastLb) step -= 0.05;

        boolean move = step != 0;
        position += step;
        if (gamepad1.a) { position = CLOSED; move = true; }
        if (gamepad1.y) { position = OPEN; move = true; }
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
        telemetry.addData("Open / closed", "%.2f / %.2f",
                OPEN, CLOSED);
        telemetry.addData("Controls", "D-pad U/D +/-0.01, bumpers +/-0.05, A closed, Y open, B 0.5, BACK reverse");
    }
}
