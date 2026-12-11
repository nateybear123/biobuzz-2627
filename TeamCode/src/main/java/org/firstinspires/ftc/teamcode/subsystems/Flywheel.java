package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

import dev.nextftc.robot.Mechanism;

// Migrated from nate-installed-pedro-right's flywheel.java to NextFTC v2 / Ivy.
public class Flywheel implements Mechanism {
    // Expansion Hub port 1; both physical motors share the "flywheel" output.
    // All velocities and tolerance are ENCODER TICKS/SECOND, not RPM. Tuning: config/ShooterConfig.
    private DcMotorEx motor;
    private double currentGoalVelocity;
    private double appliedP, appliedI, appliedD, appliedF;

    public void initialize(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "flywheel");
        // Verified on the new robot with the Shooter TeleOp (REVERSE spun backwards).
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients current = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        appliedP = current.p;
        appliedI = current.i;
        appliedD = current.d;
        appliedF = current.f;
        // NaN = keep the hub's defaults; show them on Slothboard so they can be edited from there.
        if (!Double.isFinite(ShooterConfig.VELOCITY_P)) ShooterConfig.VELOCITY_P = current.p;
        if (!Double.isFinite(ShooterConfig.VELOCITY_I)) ShooterConfig.VELOCITY_I = current.i;
        if (!Double.isFinite(ShooterConfig.VELOCITY_D)) ShooterConfig.VELOCITY_D = current.d;
        if (!Double.isFinite(ShooterConfig.VELOCITY_F)) ShooterConfig.VELOCITY_F = current.f;
        applyPidf();
        stopImmediately();
    }

    /** Sends ShooterConfig's velocity PIDF to the hub when it changed; ignores invalid entries. */
    private void applyPidf() {
        double p = ShooterConfig.VELOCITY_P, i = ShooterConfig.VELOCITY_I;
        double d = ShooterConfig.VELOCITY_D, f = ShooterConfig.VELOCITY_F;
        if (p == appliedP && i == appliedI && d == appliedD && f == appliedF) return;
        if (!(p >= 0 && i >= 0 && d >= 0 && f >= 0) || !Double.isFinite(p + i + d + f)) return;
        motor.setVelocityPIDFCoefficients(p, i, d, f);
        appliedP = p;
        appliedI = i;
        appliedD = d;
        appliedF = f;
    }

    public void setTargetVelocity(double velocity) {
        requireFinite(velocity, "Flywheel velocity");
        currentGoalVelocity = velocity;
    }

    public double getGoalVelocity() { return currentGoalVelocity; }
    public double getCurrentVelocity() { return motor.getVelocity(); }

    public boolean isAtSpeed() { return isAtSpeed(currentGoalVelocity); }

    public boolean isAtSpeed(double targetVelocity) {
        return Math.abs(getCurrentVelocity() - targetVelocity) <= ShooterConfig.SPEED_TOLERANCE;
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
        applyPidf();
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
