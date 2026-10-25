package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The only owner of the turret motor. Handles the encoder zero, limit-switch homing, soft limits
 * and the position controller.
 *
 * Hardware names: motor "turret", optional REV magnetic limit switch "turretHome" (digital port).
 */
public final class TurretAxis {
    // The zero survives from AUTO into TELEOP: the app keeps statics and the hub keeps encoder counts.
    private static boolean savedHomed;
    private static int savedZero;

    private final DcMotorEx motor;
    private final DigitalChannel homeSwitch;
    private final HomingRoutine homing = new HomingRoutine();
    private int zero;
    private boolean homed;
    private double lastError = Double.NaN;
    private String status = "Not homed";

    // Re-home-on-pass edge tracking.
    private boolean lastSwitch;
    private int passEnterTicks;

    public TurretAxis(HardwareMap map) {
        motor = map.get(DcMotorEx.class, "turret");
        motor.setPower(0);
        motor.setDirection(AimConfig.REVERSE_MOTOR ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        homeSwitch = map.tryGet(DigitalChannel.class, "turretHome");
        if (homeSwitch != null) homeSwitch.setMode(DigitalChannel.Mode.INPUT);
        lastSwitch = switchActive();

        boolean verifiable = homeSwitch == null || AimConfig.HOME_WINDOW_TICKS > 0;
        if (AimConfig.KEEP_HOME_BETWEEN_OPMODES && savedHomed && verifiable) {
            zero = savedZero;
            homed = true;
            status = "Kept home from previous OpMode";
            if (!switchAgreesWithZero()) {
                homed = false;
                savedHomed = false;
                status = "Kept home rejected: switch disagrees, re-home";
            }
        }
    }

    // ---------------------------------------------------------------- State

    public boolean hasHomeSwitch() { return homeSwitch != null; }

    public boolean switchActive() {
        return homeSwitch != null && (homeSwitch.getState() != AimConfig.HOME_SWITCH_ACTIVE_LOW);
    }

    public boolean homed() { return homed; }
    public int ticks() { return motor.getCurrentPosition(); }
    public double angle() { return (ticks() - zero) * 2 * Math.PI / AimConfig.TICKS_PER_TURN; }
    public double lastError() { return lastError; }
    public String status() { return homingActive() ? homing.message() : status; }

    /** Why the turret will not move yet; keeps a homing failure visible on telemetry. */
    private String notHomedReason() {
        return homing.state() == HomingRoutine.State.FAILED
                ? homing.message() + " - G2 left stick button = turret is pointing forward"
                : "Not homed";
    }

    private static double angleToTicks(double radians) {
        return radians / (2 * Math.PI) * AimConfig.TICKS_PER_TURN;
    }

    private void setZero(int newZero) {
        zero = newZero;
        homed = true;
        savedZero = newZero;
        savedHomed = true;
    }

    /** Only checkable once HOME_WINDOW_TICKS is measured; otherwise trusted. */
    private boolean switchAgreesWithZero() {
        if (homeSwitch == null || AimConfig.HOME_WINDOW_TICKS <= 0) return true;
        double fromMiddle = Math.abs(ticks() - (zero + angleToTicks(Math.toRadians(AimConfig.HOME_SWITCH_ANGLE_DEG))));
        double half = AimConfig.HOME_WINDOW_TICKS / 2;
        if (switchActive()) return fromMiddle <= half * (1 + AimConfig.HOME_WINDOW_TOLERANCE) + 2;
        return fromMiddle >= half * (1 - AimConfig.HOME_WINDOW_TOLERANCE) - 2;
    }

    // ---------------------------------------------------------------- Zeroing

    /** Fallback without a switch: the barrel was aligned with robot forward by hand. No motion. */
    public void confirmForwardZero() {
        cancelHoming();
        stop();
        setZero(ticks());
        status = "Zero confirmed by hand";
    }

    /**
     * Begin a limit-switch sweep. Allowed in INIT before a match (R103; the robot must be still
     * once it finishes, G304.H). Not allowed in the AUTO-to-TELEOP transition (G403).
     */
    public boolean startHoming(double now) {
        if (homeSwitch == null) { status = "No turretHome switch configured"; return false; }
        if (homed && AimConfig.calibrated()) {
            // Re-home: stay inside the known cable limits.
            homing.start(now, ticks(), switchActive(),
                    zero + angleToTicks(AimConfig.minAngle()), zero + angleToTicks(AimConfig.maxAngle()));
        } else {
            homing.start(now, ticks(), switchActive());
        }
        return true;
    }

    public boolean homingActive() { return homing.state() == HomingRoutine.State.SEARCHING; }

    public void cancelHoming() {
        if (homingActive()) { homing.cancel(); stop(); status = homing.message(); }
    }

    /** Run one homing step. Soft limits are unknown until homed, so power stays at HOME_POWER. */
    public void updateHoming(double now) {
        if (!homingActive()) return;
        double power = homing.update(now, ticks(), switchActive());
        if (homing.state() == HomingRoutine.State.DONE) {
            setZero((int) Math.round(homing.middleTicks() - angleToTicks(Math.toRadians(AimConfig.HOME_SWITCH_ANGLE_DEG))));
            stop();
            status = homing.message();
        } else if (homing.state() == HomingRoutine.State.FAILED) {
            stop();
            status = homing.message();
        } else {
            motor.setPower(Math.max(-AimConfig.HOME_POWER, Math.min(AimConfig.HOME_POWER, power)));
        }
    }

    // ---------------------------------------------------------------- Motion

    public void stop() { motor.setPower(0); }

    /** Open-loop power with soft limits. Refuses to move until homed and calibrated. */
    public void manual(double power) {
        trackSwitchPass();
        if (!homed || !AimConfig.calibrated() || !Double.isFinite(power)) {
            stop();
            status = !homed ? notHomedReason() : "Needs calibration (AimConfig limits)";
            return;
        }
        double angle = angle();
        if ((angle <= AimConfig.minAngle() && power < 0) || (angle >= AimConfig.maxAngle() && power > 0)) power = 0;
        motor.setPower(Math.max(-AimConfig.MAX_POWER, Math.min(AimConfig.MAX_POWER, power)));
        status = "Manual";
    }

    /**
     * Drive toward {@code desired} (radians from robot forward). {@code targetRate} is how fast the
     * desired angle is moving, rad/s; pass minus the robot's turn rate.
     */
    public void aim(double desired, double targetRate) {
        if (!homed || !AimConfig.calibrated()) {
            stop();
            lastError = Double.NaN;
            status = !homed ? notHomedReason() : "Needs calibration (AimConfig limits)";
            return;
        }
        double target = OdometryAim.reachable(desired, angle());
        if (!Double.isFinite(target)) {
            stop();
            lastError = Double.NaN;
            status = "No reachable target";
            return;
        }
        double error = target - angle();
        double tolerance = AimConfig.tolerance();
        double feedforward = Double.isFinite(targetRate) ? AimConfig.KV * targetRate : 0;
        double power = AimConfig.KP * error
                + AimConfig.KS * Math.max(-1, Math.min(1, error / tolerance))
                + feedforward;
        manual(power);
        lastError = error;
        status = Math.abs(error) <= tolerance ? "Aligned" : "Tracking";
    }

    /** Optional drift fix: crossing the whole switch window re-zeros the encoder. */
    private void trackSwitchPass() {
        if (homeSwitch == null) return;
        boolean active = switchActive();
        int now = ticks();
        if (active && !lastSwitch) passEnterTicks = now;
        if (!active && lastSwitch && homed && AimConfig.REHOME_ON_PASS && AimConfig.HOME_WINDOW_TICKS > 0) {
            double width = Math.abs(now - passEnterTicks);
            if (Math.abs(width - AimConfig.HOME_WINDOW_TICKS) <= AimConfig.HOME_WINDOW_TOLERANCE * AimConfig.HOME_WINDOW_TICKS) {
                double middle = (passEnterTicks + now) / 2.0;
                setZero((int) Math.round(middle - angleToTicks(Math.toRadians(AimConfig.HOME_SWITCH_ANGLE_DEG))));
            }
        }
        lastSwitch = active;
    }
}
