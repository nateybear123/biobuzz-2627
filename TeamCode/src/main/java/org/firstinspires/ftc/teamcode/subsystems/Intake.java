package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.nextftc.robot.Mechanism;

public class Intake implements Mechanism {
    // Control Hub motor port 1; Robot Configuration name: intake.
    // Speeds are encoder ticks/second, matching the previous robot's intake class.
    public static final double DEFAULT_SPEED = 950.0;
    /** Speed used to carry balls into the flywheel while the pollen blocker is open. MEASURE. */
    public static double FEED_SPEED = DEFAULT_SPEED;
    private DcMotorEx motor;
    private boolean feeding;
    private double speed = DEFAULT_SPEED;
    private double targetVelocity;

    public void initialize(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "intake");
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // TODO: Configure motor direction for this robot.
        targetVelocity = 0.0;
        stopImmediately();
    }

    // Changes the configured magnitude and updates a running intake without changing direction.
    public void setSpeed(double ticksPerSecond) {
        requireSpeed(ticksPerSecond);
        speed = ticksPerSecond;
        if (isOn()) {
            targetVelocity = Math.copySign(speed, targetVelocity);
        }
    }

    public double getSpeed() { return speed; }

    public Command changeSpeed(double deltaTicksPerSecond) {
        if (!Double.isFinite(deltaTicksPerSecond)) {
            throw new IllegalArgumentException("Speed change must be finite");
        }
        return instant(() -> setSpeed(Math.max(0.0, speed + deltaTicksPerSecond)));
    }
    public double getGoalVelocity() { return targetVelocity; }
    public double getCurrentVelocity() { return motor.getVelocity(); }
    public boolean isOn() { return targetVelocity != 0.0; }
    public boolean isReversed() { return targetVelocity < 0.0; }

    public Command turnOn() {
        return instant(() -> targetVelocity = speed);
    }

    public Command turnOn(double ticksPerSecond) {
        requireSpeed(ticksPerSecond);
        return instant(() -> {
            speed = ticksPerSecond;
            targetVelocity = speed;
        });
    }

    public Command turnOff() {
        return instant(() -> targetVelocity = 0.0);
    }

    // Starts in reverse at the configured speed, even if previously off.
    public Command reverse() {
        return instant(() -> targetVelocity = -speed);
    }

    public Command reverse(double ticksPerSecond) {
        requireSpeed(ticksPerSecond);
        return instant(() -> {
            speed = ticksPerSecond;
            targetVelocity = -speed;
        });
    }

    public Command stop() { return turnOff(); }

    /**
     * While true the intake runs forward at FEED_SPEED to push balls into the flywheel. The
     * operator's on/off/reverse choice is kept and comes back when feeding ends.
     */
    public void setFeeding(boolean feed) { feeding = feed; }
    public boolean isFeeding() { return feeding; }

    @Override
    public void periodic() {
        motor.setVelocity(feeding ? FEED_SPEED : targetVelocity);
    }

    public void stopImmediately() {
        feeding = false;
        targetVelocity = 0.0;
        motor.setVelocity(0.0);
        motor.setPower(0.0);
    }

    private static void requireSpeed(double speed) {
        if (!Double.isFinite(speed) || speed < 0.0) {
            throw new IllegalArgumentException("Intake speed must be finite and nonnegative; use reverse() for reverse");
        }
    }
}
