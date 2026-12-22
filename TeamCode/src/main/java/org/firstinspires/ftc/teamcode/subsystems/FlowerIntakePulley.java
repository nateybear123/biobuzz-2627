package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.config.IntakeConfig;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class FlowerIntakePulley implements Mechanism {
    // Flips a paddle down so driving up to a FLOWER knocks its balls out for the intake.
    // Two servos, one on each side, pull the same paddle. Each has its OWN up and down position
    // (IntakeConfig FLOWER_* for servo 1, FLOWER_2_* for servo 2), so a servo that is mounted
    // mirrored, sits at a different angle or has a different range still ends where the other does.
    // Between up and down both follow one shared 0..1 "fraction" that sweeps over FLOWER_MOVE_S,
    // so they travel together instead of each running at its own top speed.
    // UP is the stowed position and must keep the robot inside its 18-inch starting size.
    private boolean down, commanded;
    /** Where the servos are being sent now: 0 = up, 1 = down. Sweeps toward the target in periodic(). */
    private double fraction;
    private double lastStep = Double.NaN;
    /** Servo 2 could not be used (not in the Robot Configuration): servo 1 carries on alone. */
    private boolean servo2Missing;

    // Robot Configuration names: flowerIntakePulley (Control Hub servo port 0) and flowerIntakePulley2.
    // Assumes five-turn POSITIONAL servos, not continuous rotation.
    // Rebuilt in initialize() every OpMode: this mechanism lives in the shared robot object, and a
    // NextServo kept from a previous OpMode would skip re-sending a position equal to its cache.
    // Cache tolerance 0: NextServo's default drops any change of 0.01 or less, which would stop the
    // sweep up to 0.01 (18 degrees of a five-turn servo) short of its end and ignore small config edits.
    private NextServo servo = new NextServo("flowerIntakePulley", 0.0);
    private NextServo servo2 = new NextServo("flowerIntakePulley2", 0.0);

    public FlowerIntakePulley() {
        // Positions are normalized from 0 to 1, not a count of turns.
    }

    public void initialize() {
        servo = new NextServo("flowerIntakePulley", 0.0);
        servo2 = new NextServo("flowerIntakePulley2", 0.0);
        commanded = false;
        servo2Missing = false;
        lastStep = Double.NaN;
    }

    private static double now() { return System.nanoTime() / 1e9; }

    /** Servo 1 position for a fraction (0 = up, 1 = down). */
    public static double position1(double fraction) {
        return IntakeConfig.FLOWER_UP_POSITION + fraction * (IntakeConfig.FLOWER_DOWN_POSITION - IntakeConfig.FLOWER_UP_POSITION);
    }

    /** Servo 2 position for the same fraction. */
    public static double position2(double fraction) {
        return IntakeConfig.FLOWER_2_UP_POSITION + fraction * (IntakeConfig.FLOWER_2_DOWN_POSITION - IntakeConfig.FLOWER_2_UP_POSITION);
    }

    /**
     * The fraction after {@code dt} seconds of sweeping toward {@code target}; a full sweep takes
     * {@code moveS} seconds. moveS of 0 or less (or not a number) jumps straight to the target.
     */
    public static double approach(double fraction, double target, double dt, double moveS) {
        if (!(moveS > 0) || !Double.isFinite(fraction)) return target;
        double step = Math.max(0, dt) / moveS;
        return fraction + Math.max(-step, Math.min(step, target - fraction));
    }

    private static boolean valid(double position) { return Double.isFinite(position) && position >= 0.0 && position <= 1.0; }

    /** A position outside 0..1 typed on Slothboard is ignored instead of stopping the OpMode. */
    private void send() {
        if (!IntakeConfig.FLOWER_ENABLED) return; // Master switch: nothing is ever sent.
        double p1 = position1(fraction), p2 = position2(fraction);
        if (valid(p1)) servo.setPosition(p1);
        if (IntakeConfig.FLOWER_2_ENABLED && !servo2Missing && valid(p2)) {
            try {
                servo2.setPosition(p2);
            } catch (RuntimeException e) {
                servo2Missing = true; // Not configured: never stop a match for it.
            }
        }
    }

    public void setDown(boolean value) {
        down = value;
        // First command of an OpMode: where the servos really are is unknown, so go straight there.
        if (!commanded || !(IntakeConfig.FLOWER_MOVE_S > 0)) fraction = value ? 1 : 0;
        commanded = true;
        lastStep = now();
        send();
    }

    /**
     * Sweeps both servos toward the commanded end, and re-sends the configured positions so
     * Slothboard edits apply without toggling. Only after the OpMode has commanded the pulley.
     */
    @Override
    public void periodic() {
        if (!commanded) return;
        double now = now();
        fraction = approach(fraction, down ? 1 : 0, Double.isNaN(lastStep) ? 0 : now - lastStep, IntakeConfig.FLOWER_MOVE_S);
        lastStep = now;
        send();
    }

    public boolean isDown() { return down; }

    /** For telemetry: commanded end, whether it is still sweeping, and the state of servo 2. */
    public String status() {
        if (!IntakeConfig.FLOWER_ENABLED) return "DISABLED (IntakeConfig.FLOWER_ENABLED): not moving";
        boolean moving = commanded && fraction != (down ? 1 : 0);
        return (down ? "DOWN" : "up") + (moving ? " (moving)" : "")
                + (!IntakeConfig.FLOWER_2_ENABLED ? " | servo 2 OFF (FLOWER_2_ENABLED)"
                : servo2Missing ? " | servo 2 NOT FOUND in Robot Configuration (flowerIntakePulley2)" : "");
    }

    public Command down() { return instant(() -> setDown(true)); }
    public Command up() { return instant(() -> setDown(false)); }
    public Command toggle() { return instant(() -> setDown(!down)); }
}
