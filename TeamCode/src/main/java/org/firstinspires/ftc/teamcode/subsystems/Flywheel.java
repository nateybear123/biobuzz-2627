package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

import dev.nextftc.robot.Mechanism;

// Migrated from nate-installed-pedro-right's flywheel.java to NextFTC v2 / Ivy.
public class Flywheel implements Mechanism {
    // Expansion Hub port 1; both physical motors share the "flywheel" output.
    // All velocities and tolerance are ENCODER TICKS/SECOND, not RPM. Tuning: config/ShooterConfig.
    private DcMotorEx motor;
    private double currentGoalVelocity;
    private double appliedP, appliedI, appliedD, appliedF;
    private VoltageSensor battery;
    private double batteryVolts = Double.NaN;
    private long lastVoltageRead;

    public void initialize(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "flywheel");
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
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

    /**
     * Sends ShooterConfig's velocity PIDF to the hub when it changed; ignores invalid entries.
     * With VOLTAGE_COMPENSATION the gains are scaled by NOMINAL_VOLTAGE / battery voltage: the hub's
     * output is a fraction of battery voltage, so this keeps spin-up and recovery the same as the
     * battery drains. The config values are therefore "gains at NOMINAL_VOLTAGE".
     */
    private void applyPidf() {
        double scale = voltageScale();
        double p = ShooterConfig.VELOCITY_P * scale, i = ShooterConfig.VELOCITY_I * scale;
        double d = ShooterConfig.VELOCITY_D * scale, f = ShooterConfig.VELOCITY_F * scale;
        if (!(p >= 0 && i >= 0 && d >= 0 && f >= 0) || !Double.isFinite(p + i + d + f)) return;
        // Resending costs a hub command, so skip changes under 0.5% (about 0.06 V).
        if (close(p, appliedP) && close(i, appliedI) && close(d, appliedD) && close(f, appliedF)) return;
        motor.setVelocityPIDFCoefficients(p, i, d, f);
        appliedP = p;
        appliedI = i;
        appliedD = d;
        appliedF = f;
    }

    private static boolean close(double a, double b) {
        return Math.abs(a - b) <= 0.005 * Math.max(Math.abs(a), Math.abs(b)) || a == b;
    }

    /** NOMINAL_VOLTAGE / smoothed battery voltage, or 1 when compensation is off or the reading is bad. */
    private double voltageScale() {
        if (!ShooterConfig.VOLTAGE_COMPENSATION || battery == null) return 1.0;
        long now = System.nanoTime();
        // A voltage read is its own hub transaction (not in the bulk read): sample about 5 times a second.
        if (Double.isNaN(batteryVolts) || now - lastVoltageRead > 200_000_000L) {
            lastVoltageRead = now;
            double volts = battery.getVoltage();
            if (volts > 6 && volts < 16) {
                // Smooth out the dip while the flywheel/drive pull current.
                batteryVolts = Double.isNaN(batteryVolts) ? volts : batteryVolts + 0.3 * (volts - batteryVolts);
            }
        }
        if (!(batteryVolts > 6)) return 1.0;
        return Math.max(0.8, Math.min(1.5, ShooterConfig.NOMINAL_VOLTAGE / batteryVolts));
    }

    /** Smoothed battery voltage used for compensation, NaN before the first reading. */
    public double getBatteryVoltage() { return batteryVolts; }

    public void setTargetVelocity(double velocity) {
        requireFinite(velocity, "Flywheel velocity");
        currentGoalVelocity = velocity;
    }

    public double getGoalVelocity() { return currentGoalVelocity; }
    public double getCurrentVelocity() { return motor.getVelocity(); }

    /** When the speed last entered the at-speed window for the current goal; NaN = outside it. */
    private double inWindowSince = Double.NaN;

    /**
     * At the goal speed AND has stayed within SPEED_TOLERANCE for AT_SPEED_SETTLE_S. The settle
     * time stops a READY while the speed is still overshooting during spin-up (first ball too fast).
     */
    public boolean isAtSpeed() {
        if (currentGoalVelocity <= 0 || !isAtSpeed(currentGoalVelocity)) return false;
        return Double.isFinite(inWindowSince) && now() - inWindowSince >= ShooterConfig.AT_SPEED_SETTLE_S;
    }

    private static double now() { return System.nanoTime() / 1e9; }

    /** Instantaneous: within SPEED_TOLERANCE of {@code targetVelocity} right now (no settle time). */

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
        boolean inWindow = currentGoalVelocity > 0 && isAtSpeed(currentGoalVelocity);
        if (!inWindow) inWindowSince = Double.NaN;
        else if (Double.isNaN(inWindowSince)) inWindowSince = now();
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
