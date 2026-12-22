package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Checks the two goBILDA RGB Indicator Lights. Each is configured as a Servo ("light1", "light2");
 * the servo position picks the color.
 * A: next color on light 1. B: next color on light 2. Y: next color on both. X: both off.
 * D-pad up/down: nudge both by 0.01 (fine color sweep).
 */
@TeleOp(name = "Indicator Light Test", group = "Tests")
public class IndicatorLightTest extends LinearOpMode {
    private static final String[] NAMES = {"OFF", "RED", "ORANGE", "YELLOW", "SAGE", "GREEN", "AZURE",
            "BLUE", "INDIGO", "VIOLET", "WHITE"};
    private static final double[] POSITIONS = {0.0, 0.277, 0.333, 0.388, 0.444, 0.500, 0.555,
            0.611, 0.666, 0.722, 1.0};

    private final double[] position = {0, 0};
    private final String[] label = {"OFF", "OFF"};

    @Override
    public void runOpMode() {
        Servo[] lights = {hardwareMap.tryGet(Servo.class, "light1"), hardwareMap.tryGet(Servo.class, "light2")};
        telemetry.addData("light1", lights[0] != null ? "Found" : "NOT FOUND in Robot Configuration");
        telemetry.addData("light2", lights[1] != null ? "Found" : "NOT FOUND in Robot Configuration");
        telemetry.addLine("Press PLAY");
        telemetry.update();
        waitForStart();

        int[] index = {0, 0};
        boolean lastA = false, lastB = false, lastX = false, lastY = false, lastUp = false, lastDown = false;
        while (opModeIsActive()) {
            boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            if (a && !lastA) step(index, 0);
            if (b && !lastB) step(index, 1);
            if (y && !lastY) { step(index, 0); index[1] = index[0]; set(index, 1); }
            if (x && !lastX) { index[0] = index[1] = 0; set(index, 0); set(index, 1); }
            if ((up && !lastUp) || (down && !lastDown)) {
                for (int i = 0; i < 2; i++) {
                    position[i] = Math.max(0, Math.min(1, position[i] + (up ? 0.01 : -0.01)));
                    label[i] = "custom";
                }
            }
            lastA = a; lastB = b; lastX = x; lastY = y; lastUp = up; lastDown = down;

            for (int i = 0; i < 2; i++) {
                if (lights[i] != null) lights[i].setPosition(position[i]);
                telemetry.addData("light" + (i + 1), lights[i] == null ? "NOT FOUND"
                        : String.format("%s (%.3f)", label[i], position[i]));
            }
            telemetry.addLine("A light1 | B light2 | Y both | X off | D-pad up/down fine");
            telemetry.update();
            sleep(20);
        }
    }

    private void step(int[] index, int light) {
        index[light] = (index[light] + 1) % POSITIONS.length;
        set(index, light);
    }

    private void set(int[] index, int light) {
        position[light] = POSITIONS[index[light]];
        label[light] = NAMES[index[light]];
    }
}
