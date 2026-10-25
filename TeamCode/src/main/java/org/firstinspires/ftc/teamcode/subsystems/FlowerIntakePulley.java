package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class FlowerIntakePulley implements Mechanism {
    // Flips a paddle down so driving up to a FLOWER knocks its balls out for the intake.
    // Placeholder positions: calibrate these for the actual string travel.
    // UP is the stowed position and must keep the robot inside its 18-inch starting size.
    public static final double DOWN_POSITION = 1.0;
    public static final double UP_POSITION = 0.0;
    private boolean down;

    // Control Hub servo port 0; Robot Configuration name: flowerIntakePulley.
    // Assumes a five-turn POSITIONAL servo, not continuous rotation.
    // Rebuilt in initialize() every OpMode: this mechanism lives in the shared robot object, and a
    // NextServo kept from a previous OpMode would skip re-sending a position equal to its cache.
    private NextServo servo = new NextServo("flowerIntakePulley");

    public FlowerIntakePulley() {
        // TODO: Set direction and PWM range for the actual servo model.
        // TODO: Measure usable string travel and update DOWN_POSITION/UP_POSITION.
        // Positions are normalized from 0 to 1, not a count of turns.
    }

    public void initialize() {
        servo = new NextServo("flowerIntakePulley");
    }

    public void setPosition(double position) {
        if (!Double.isFinite(position) || position < 0.0 || position > 1.0) {
            throw new IllegalArgumentException("Servo position must be between 0 and 1");
        }
        servo.setPosition(position);
    }

    // Completes when the target is sent; it does not wait for physical movement.
    public Command moveTo(double position) {
        return instant(() -> setPosition(position));
    }

    public void setDown(boolean value) {
        down = value;
        setPosition(down ? DOWN_POSITION : UP_POSITION);
    }

    public boolean isDown() { return down; }

    public Command down() { return instant(() -> setDown(true)); }
    public Command up() { return instant(() -> setDown(false)); }
    public Command toggle() { return instant(() -> setDown(!down)); }
}
