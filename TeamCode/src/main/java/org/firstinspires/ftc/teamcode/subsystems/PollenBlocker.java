package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class PollenBlocker implements Mechanism {
    // Placeholder positions: calibrate these for the actual linkage.
    public static final double OPEN_POSITION = 1.0;
    public static final double CLOSED_POSITION = 0.0;

    // Axon MAX servo, used in positional mode.
    // Control Hub servo port 1; Robot Configuration name: pollenBlocker.
    // Rebuilt in initialize() every OpMode: this mechanism lives in the shared robot object, and a
    // NextServo kept from a previous OpMode would skip re-sending a position equal to its cache.
    private NextServo servo = new NextServo("pollenBlocker");

    public PollenBlocker() {
        // TODO: Set direction and PWM range to match the Axon MAX's programmed setup.
        // TODO: Measure and update OPEN_POSITION and CLOSED_POSITION.
    }

    public void initialize() {
        servo = new NextServo("pollenBlocker");
    }

    public void setPosition(double position) {
        if (!Double.isFinite(position) || position < 0.0 || position > 1.0) {
            throw new IllegalArgumentException("Servo position must be between 0 and 1");
        }
        servo.setPosition(position);
    }

    /** Direct control for the shot gate; NextServo only sends a new position when it changes. */
    public void setOpen(boolean open) {
        setPosition(open ? OPEN_POSITION : CLOSED_POSITION);
    }

    // Completes when the target is sent; it does not wait for physical movement.
    public Command moveTo(double position) {
        return instant(() -> setPosition(position));
    }

    public Command open() {
        return moveTo(OPEN_POSITION);
    }

    public Command close() {
        return moveTo(CLOSED_POSITION);
    }
}
