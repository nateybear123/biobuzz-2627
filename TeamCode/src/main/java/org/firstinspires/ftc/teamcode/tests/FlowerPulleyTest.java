package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakePulley;

/**
 * Flower intake pulley calibration for the two servos. Nothing moves until a button is pressed
 * after PLAY, and only the selected servo(s) move. Start with the paddle UP.
 *
 * Gamepad1: X = select servo 1 / servo 2 / BOTH.
 *   One servo selected: D-pad up/down +/-0.01, bumpers +/-0.05, A = its DOWN, Y = its UP. The
 *   number shown is exactly what that servo is sent. Find each servo's UP and DOWN on its own and
 *   copy them to IntakeConfig: servo 1 -> FLOWER_UP/DOWN_POSITION, servo 2 -> FLOWER_2_UP/DOWN_POSITION.
 *   BOTH selected: A = down, Y = up, D-pad up/down moves 5% of the way. Both servos sweep together
 *   over FLOWER_MOVE_S, exactly as the robot code does. Use it last, to check the two sides stay level.
 */
@TeleOp(name = "Flower Pulley Test", group = "Tests")
public class FlowerPulleyTest extends OpMode {
    private static final String[] SELECT = {"servo 1 only", "servo 2 only", "BOTH together"};
    private final Servo[] servos = new Servo[2];
    /** Last value for each servo (what it is sent once {@code sent} is true). */
    private final double[] position = new double[2];
    private final boolean[] sent = new boolean[2];
    private int select;
    /** BOTH: 0 = up, 1 = down. */
    private double fraction, target;
    private boolean bothSent;
    private double lastTime = Double.NaN;
    private boolean lastUp, lastDown, lastLb, lastRb, lastX;

    @Override public void init() {
        servos[0] = hardwareMap.tryGet(Servo.class, "flowerIntakePulley");
        servos[1] = hardwareMap.tryGet(Servo.class, "flowerIntakePulley2");
        position[0] = IntakeConfig.FLOWER_UP_POSITION;
        position[1] = IntakeConfig.FLOWER_2_UP_POSITION;
    }

    @Override public void init_loop() { found(); }

    private void found() {
        telemetry.addData("flowerIntakePulley", servos[0] != null ? "Found" : "NOT FOUND in Robot Configuration");
        telemetry.addData("flowerIntakePulley2", servos[1] != null ? "Found" : "NOT FOUND in Robot Configuration");
    }

    private static double config(int servo, boolean down) {
        return servo == 0 ? (down ? IntakeConfig.FLOWER_DOWN_POSITION : IntakeConfig.FLOWER_UP_POSITION)
                : (down ? IntakeConfig.FLOWER_2_DOWN_POSITION : IntakeConfig.FLOWER_2_UP_POSITION);
    }

    @Override public void loop() {
        found();
        double now = getRuntime();
        double dt = Double.isNaN(lastTime) ? 0 : now - lastTime;
        lastTime = now;
        if (gamepad1.x && !lastX) select = (select + 1) % SELECT.length; // Nothing moves on a new selection.

        boolean up = gamepad1.dpad_up && !lastUp, down = gamepad1.dpad_down && !lastDown;
        boolean rb = gamepad1.right_bumper && !lastRb, lb = gamepad1.left_bumper && !lastLb;

        if (select < 2) {
            int i = select;
            double step = (up ? 0.01 : 0) - (down ? 0.01 : 0) + (rb ? 0.05 : 0) - (lb ? 0.05 : 0);
            boolean move = step != 0;
            position[i] += step;
            if (gamepad1.a) { position[i] = config(i, true); move = true; }
            if (gamepad1.y) { position[i] = config(i, false); move = true; }
            position[i] = Range.clip(position[i], 0.0, 1.0);
            if (move) sent[i] = true;
            if (IntakeConfig.FLOWER_ENABLED && sent[i] && servos[i] != null) servos[i].setPosition(position[i]);
        } else {
            boolean move = up || down;
            target += (up ? 0.05 : 0) - (down ? 0.05 : 0);
            if (gamepad1.a) { target = 1; move = true; }
            if (gamepad1.y) { target = 0; move = true; }
            target = Range.clip(target, 0.0, 1.0);
            if (move) bothSent = true;
            if (bothSent) {
                fraction = FlowerIntakePulley.approach(fraction, target, dt, IntakeConfig.FLOWER_MOVE_S);
                position[0] = Range.clip(FlowerIntakePulley.position1(fraction), 0.0, 1.0);
                position[1] = Range.clip(FlowerIntakePulley.position2(fraction), 0.0, 1.0);
                for (int i = 0; i < 2; i++) {
                    sent[i] = true;
                    if (IntakeConfig.FLOWER_ENABLED && servos[i] != null) servos[i].setPosition(position[i]);
                }
            }
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLb = gamepad1.left_bumper;
        lastRb = gamepad1.right_bumper;
        lastX = gamepad1.x;

        if (!IntakeConfig.FLOWER_ENABLED) telemetry.addData("DISABLED", "IntakeConfig.FLOWER_ENABLED is false: nothing is sent");
        telemetry.addData("Moving (X to change)", SELECT[select]);
        telemetry.addData("Servo 1 sent", sent[0] ? String.format("%.2f", position[0]) : "nothing yet (press a button)");
        telemetry.addData("Servo 2 sent", sent[1] ? String.format("%.2f", position[1]) : "nothing yet (press a button)");
        if (select == 2) telemetry.addData("BOTH", "%.0f%% of the way down (target %.0f%%), sweep %.2f s",
                fraction * 100, target * 100, IntakeConfig.FLOWER_MOVE_S);
        telemetry.addData("Config servo 1 up / down", "%.2f / %.2f", IntakeConfig.FLOWER_UP_POSITION, IntakeConfig.FLOWER_DOWN_POSITION);
        telemetry.addData("Config servo 2 up / down", "%.2f / %.2f", IntakeConfig.FLOWER_2_UP_POSITION, IntakeConfig.FLOWER_2_DOWN_POSITION);
        telemetry.addData("Controls", select < 2 ? "X select, D-pad U/D +/-0.01, bumpers +/-0.05, A its down, Y its up"
                : "X select, A down, Y up, D-pad U/D 5% steps");
    }
}
