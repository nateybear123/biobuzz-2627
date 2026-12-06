package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.nextftc.robot.Mechanism;

// Migrated from nate-installed-pedro-right's flywheel.java to NextFTC v2 / Ivy.
public class Flywheel implements Mechanism {
    // Expansion Hub port 1; both physical motors share the "flywheel" output.
    // All velocities and tolerance are ENCODER TICKS/SECOND, not RPM.
    public static final double SPEED_TOLERANCE = 200.0;
    private DcMotorEx motor;
    private double currentGoalVelocity;

    public void initialize(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "flywheel");
        // Verified on the new robot with the Shooter TeleOp (REVERSE spun backwards).
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        stopImmediately();
    }

    public void setTargetVelocity(double velocity) {
        requireFinite(velocity, "Flywheel velocity");
        currentGoalVelocity = velocity;
    }

    public double getGoalVelocity() { return currentGoalVelocity; }
    public double getCurrentVelocity() { return motor.getVelocity(); }

    public boolean isAtSpeed() { return isAtSpeed(currentGoalVelocity); }

    public boolean isAtSpeed(double targetVelocity) {
        return Math.abs(getCurrentVelocity() - targetVelocity) <= SPEED_TOLERANCE;
    }

    // These commands leave the selected speed active after normal completion,
    // matching the old class so a following feed command can use the spinning flywheel.
    // Interruption stops the flywheel.
    public Command runUntilAtSpeed(double velocity) {
        requireFinite(velocity, "Flywheel velocity");
        return velocityCommand(velocity).setDone(() -> isAtSpeed(velocity));
    }

    public Command runUntilAtSpeedOrTimeout(double velocity, double timeoutSeconds) {
        requireDuration(timeoutSeconds);
        requireFinite(velocity, "Flywheel velocity");
        final long[] startTime = {0};
        return velocityCommand(velocity)
                .setStart(() -> {
                    setTargetVelocity(velocity);
                    startTime[0] = System.nanoTime();
                })
                .setDone(() -> isAtSpeed(velocity) || elapsed(startTime[0]) >= timeoutSeconds);
    }

    // Duration is time at the requested setpoint, not time after reaching speed.
    public Command runForDuration(double velocity, double durationSeconds) {
        requireDuration(durationSeconds);
        requireFinite(velocity, "Flywheel velocity");
        final long[] startTime = {0};
        return velocityCommand(velocity)
                .setStart(() -> {
                    setTargetVelocity(velocity);
                    startTime[0] = System.nanoTime();
                })
                .setDone(() -> elapsed(startTime[0]) >= durationSeconds);
    }

    // Keeps ownership until cancelled; cancellation stops the motor.
    public Command runAtVelocity(double velocity) {
        requireFinite(velocity, "Flywheel velocity");
        return velocityCommand(velocity).setDone(() -> false);
    }

    // Sets the speed and finishes immediately, preserving the old sequence API.
    public Command runAtVelocityAuto(double velocity) {
        requireFinite(velocity, "Flywheel velocity");
        return instant(() -> setTargetVelocity(velocity));
    }

    public Command stop() { return instant(this::stopImmediately); }
    public Command stopImmediate() { return stop(); }

    @Override
    public void periodic() {
        if (motor == null) return; // Not configured (e.g. the no-turret test TeleOp).
        motor.setVelocity(currentGoalVelocity);
    }

    public void stopImmediately() {
        currentGoalVelocity = 0.0;
        motor.setVelocity(0.0);
        motor.setPower(0.0);
    }

    private CommandBuilder velocityCommand(double velocity) {
        return new CommandBuilder()
                .requiring(this)
                .setStart(() -> setTargetVelocity(velocity))
                .setEnd(condition -> {
                    if (condition != EndCondition.NATURALLY) stopImmediately();
                });
    }

    private static double elapsed(long startTime) {
        return (System.nanoTime() - startTime) / 1e9;
    }

    private static void requireDuration(double duration) {
        requireFinite(duration, "Duration");
        if (duration < 0.0) throw new IllegalArgumentException("Duration must be nonnegative");
    }

    private static void requireFinite(double value, String name) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException(name + " must be finite");
    }
}
