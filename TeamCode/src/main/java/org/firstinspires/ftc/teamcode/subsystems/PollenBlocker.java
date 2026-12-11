package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.config.TransferConfig;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class PollenBlocker implements Mechanism {
    // Positions: TransferConfig.BLOCKER_OPEN_POSITION / BLOCKER_CLOSED_POSITION.

    // Axon MAX servo, used in positional mode.
    // Control Hub servo port 1; Robot Configuration name: pollenBlocker.
    // Rebuilt in initialize() every OpMode: this mechanism lives in the shared robot object, and a
    // NextServo kept from a previous OpMode would skip re-sending a position equal to its cache.
    private NextServo servo = new NextServo("pollenBlocker");

    public PollenBlocker() {
        // TODO: Set direction and PWM range to match the Axon MAX's programmed setup.
        // TODO: Measure and update the positions in TransferConfig.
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

    /**
     * Direct control for the shot gate, called every loop, so Slothboard edits apply at once.
     * NextServo only sends a new position when it changes. A position outside 0..1 typed on
     * Slothboard is ignored instead of stopping the OpMode.
     */
    public void setOpen(boolean open) {
        double position = open ? TransferConfig.BLOCKER_OPEN_POSITION : TransferConfig.BLOCKER_CLOSED_POSITION;
        if (Double.isFinite(position) && position >= 0.0 && position <= 1.0) servo.setPosition(position);
    }

    // Completes when the target is sent; it does not wait for physical movement.
    public Command moveTo(double position) {
        return instant(() -> setPosition(position));
    }

    public Command open() {
        return instant(() -> setOpen(true));
    }

    public Command close() {
        return instant(() -> setOpen(false));
    }
}
