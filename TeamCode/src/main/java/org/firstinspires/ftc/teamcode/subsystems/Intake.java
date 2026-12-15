package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.TransferConfig;

import dev.nextftc.robot.Mechanism;

public class Intake implements Mechanism {
    // Control Hub motor port 1; Robot Configuration name: intake.
    // No encoder cable: open-loop motor power, 0 to 1 (reverse is negative).
    // Tuning: config/IntakeConfig (speeds) and config/TransferConfig (FEED_SPEED).
    private DcMotorEx motor;
    private boolean feeding;
    private double speed = IntakeConfig.DEFAULT_SPEED;
    private double targetPower;

    public void initialize(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "intake");
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(IntakeConfig.REVERSE_MOTOR ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        targetPower = 0.0;
        speed = clampSpeed(IntakeConfig.DEFAULT_SPEED);
        stopImmediately();
    }

    // Changes the configured magnitude and updates a running intake without changing direction.
    public void setSpeed(double power) {
        requireSpeed(power);
        speed = power;
        if (isOn()) {
            targetPower = Math.copySign(speed, targetPower);
        }
    }

    public double getSpeed() { return speed; }

    /** Direct TeleOp intent; feeding still takes priority in periodic(). */
    public void setRunning(boolean on, boolean reverse) {
        targetPower = reverse ? -speed : on ? speed : 0.0;
    }

    public Command changeSpeed(double deltaPower) {
        if (!Double.isFinite(deltaPower)) {
            throw new IllegalArgumentException("Speed change must be finite");
        }
        return instant(() -> setSpeed(clampSpeed(speed + deltaPower)));
    }

    /** One IntakeConfig.SPEED_STEP up or down; the step is read when the button is pressed. */
    public Command increaseSpeed() { return instant(() -> setSpeed(clampSpeed(speed + IntakeConfig.SPEED_STEP))); }
    public Command decreaseSpeed() { return instant(() -> setSpeed(clampSpeed(speed - IntakeConfig.SPEED_STEP))); }

    private static double clampSpeed(double power) {
        return Double.isFinite(power) ? Math.min(1.0, Math.max(0.0, power)) : 0.0;
    }

    /** TransferConfig.FEED_SPEED, kept within the motor's -1..1 range. */
    private static double feedSpeed() {
        double feed = TransferConfig.FEED_SPEED;
        return Double.isFinite(feed) ? Math.min(1.0, Math.max(-1.0, feed)) : 0.0;
    }
    /** Power currently commanded, including feeding. */
    public double getPower() { return feeding ? feedSpeed() : targetPower; }
    public boolean isOn() { return targetPower != 0.0; }
    public boolean isReversed() { return targetPower < 0.0; }

    public Command turnOn() {
        return instant(() -> targetPower = speed);
    }

    public Command turnOn(double power) {
        requireSpeed(power);
        return instant(() -> {
            speed = power;
            targetPower = speed;
        });
    }

    public Command turnOff() {
        return instant(() -> targetPower = 0.0);
    }

    // Starts in reverse at the configured speed, even if previously off.
    public Command reverse() {
        return instant(() -> targetPower = -speed);
    }

    public Command reverse(double power) {
        requireSpeed(power);
        return instant(() -> {
            speed = power;
            targetPower = -speed;
        });
    }

    public Command stop() { return turnOff(); }

    /**
     * While true the intake runs forward at TransferConfig.FEED_SPEED to push balls into the flywheel. The
     * operator's on/off/reverse choice is kept and comes back when feeding ends.
     */
    public void setFeeding(boolean feed) { feeding = feed; }
    public boolean isFeeding() { return feeding; }

    @Override
    public void periodic() {
        motor.setPower(getPower());
    }

    public void stopImmediately() {
        feeding = false;
        targetPower = 0.0;
        motor.setPower(0.0);
    }

    private static void requireSpeed(double speed) {
        if (!Double.isFinite(speed) || speed < 0.0 || speed > 1.0) {
            throw new IllegalArgumentException("Intake speed must be between 0 and 1; use reverse() for reverse");
        }
    }
}
