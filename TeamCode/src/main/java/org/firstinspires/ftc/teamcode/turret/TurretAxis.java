package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.TurretAbsoluteConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.config.TurretHomingConfig;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The only owner of the turret motor. Handles the encoder zero, soft limits and the position
 * controller. The zero comes from the absolute encoder when one is configured and calibrated
 * (no motion needed), otherwise from a limit-switch sweep or a hand zero.
 *
 * Hardware names: motor "turret", optional absolute encoder "turretAbs" (analog port), optional
 * REV magnetic limit switch "turretHome" (digital port).
 */
public final class TurretAxis {
    // The zero survives from AUTO into TELEOP: the app keeps statics and the hub keeps encoder counts.
    private static boolean savedHomed;
    private static int savedZero;

    private final DcMotorEx motor;
    private final DigitalChannel homeSwitch;
    private final AnalogInput absolute;
    private final HomingRoutine homing = new HomingRoutine();
    private int zero;
    private boolean homed;
    private double lastError = Double.NaN;
    private double power;
    private String status = "Not homed";

    // Re-home-on-pass edge tracking.
    private boolean lastSwitch;
    private int passEnterTicks;

    public TurretAxis(HardwareMap map) {
        motor = map.get(DcMotorEx.class, "turret");
        motor.setPower(0);
        motor.setDirection(TurretConfig.REVERSE_MOTOR ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        homeSwitch = map.tryGet(DigitalChannel.class, "turretHome");
        if (homeSwitch != null) homeSwitch.setMode(DigitalChannel.Mode.INPUT);
        absolute = map.tryGet(AnalogInput.class, "turretAbs");
        lastSwitch = switchActive();

        boolean verifiable = homeSwitch == null || TurretHomingConfig.HOME_WINDOW_TICKS > 0;
        if (TurretHomingConfig.KEEP_HOME_BETWEEN_OPMODES && savedHomed && verifiable) {
            zero = savedZero;
            homed = true;
            status = "Kept home from previous OpMode";
            if (!switchAgreesWithZero()) {
                homed = false;
                savedHomed = false;
                status = "Kept home rejected: switch disagrees, re-home";
            }
        }
        if (absolute != null && !zeroFromAbsolute()) status = "Absolute encoder needs calibration (Turret Absolute)";
    }

    // ---------------------------------------------------------------- State

    public boolean hasHomeSwitch() { return homeSwitch != null; }

    public boolean switchActive() {
        return homeSwitch != null && (homeSwitch.getState() != TurretHomingConfig.HOME_SWITCH_ACTIVE_LOW);
    }

    public boolean homed() { return homed; }
    public int ticks() { return motor.getCurrentPosition(); }
    public double angle() { return (ticks() - zero) * 2 * Math.PI / TurretConfig.TICKS_PER_TURN; }
    public double lastError() { return lastError; }
    /** Last power sent to the turret motor. */
    public double power() { return power; }
    public String status() { return homingActive() ? homing.message() : status; }

    /** Why the turret will not move yet; keeps a homing failure visible on telemetry. */
    private String notHomedReason() {
        return homing.state() == HomingRoutine.State.FAILED
                ? homing.message() + " - G2 left stick button = turret is pointing forward"
                : "Not homed";
    }

    private static double angleToTicks(double radians) {
        return radians / (2 * Math.PI) * TurretConfig.TICKS_PER_TURN;
    }

    private void setZero(int newZero) {
        zero = newZero;
        homed = true;
        savedZero = newZero;
        savedHomed = true;
    }

    /** Only checkable once HOME_WINDOW_TICKS is measured; otherwise trusted. */
    private boolean switchAgreesWithZero() {
        if (homeSwitch == null || TurretHomingConfig.HOME_WINDOW_TICKS <= 0) return true;
        double fromMiddle = Math.abs(ticks() - (zero + angleToTicks(Math.toRadians(TurretHomingConfig.HOME_SWITCH_ANGLE_DEG))));
        double half = TurretHomingConfig.HOME_WINDOW_TICKS / 2;
        if (switchActive()) return fromMiddle <= half * (1 + TurretHomingConfig.HOME_WINDOW_TOLERANCE) + 2;
        return fromMiddle >= half * (1 - TurretHomingConfig.HOME_WINDOW_TOLERANCE) - 2;
    }

    // ---------------------------------------------------------------- Absolute encoder

    /** An absolute encoder is plugged in and calibrated, so it owns the zero. */
    public boolean hasAbsolute() { return absolute != null && TurretAbsoluteConfig.calibrated(); }
    public boolean absoluteConnected() { return absolute != null; }
    public double absoluteVolts() { return absolute == null ? Double.NaN : absolute.getVoltage(); }

    /** Raw absolute encoder reading, 0-360 degrees of the encoder's own shaft. NaN without one. */
    public double absoluteDegrees() {
        if (absolute == null) return Double.NaN;
        return Math.max(0, Math.min(1, absolute.getVoltage() / TurretAbsoluteConfig.MAX_VOLTS)) * 360;
    }

    /** Turret angle the absolute encoder reports right now, radians; NaN if not calibrated. */
    public double absoluteAngle() {
        return hasAbsolute() ? angleFromAbsolute(absoluteDegrees(), TurretAbsoluteConfig.FORWARD_DEG,
                TurretAbsoluteConfig.ENCODER_TURNS_PER_TURRET_TURN) : Double.NaN;
    }

    /**
     * Turret angle (radians) for an encoder reading. When the encoder turns more than once per
     * turret turn the reading repeats, and this picks the answer nearest forward.
     */
    public static double angleFromAbsolute(double encoderDeg, double forwardDeg, double encoderTurnsPerTurretTurn) {
        double delta = (encoderDeg - forwardDeg) % 360;
        if (delta > 180) delta -= 360;
        if (delta <= -180) delta += 360;
        return Math.toRadians(delta / encoderTurnsPerTurretTurn);
    }

    /** Set the zero from the absolute encoder. No motion. False if there is none or it is uncalibrated. */
    public boolean zeroFromAbsolute() {
        double angle = absoluteAngle();
        if (!Double.isFinite(angle)) return false;
        if (homed) {
            // The reading repeats every repeatDegrees() of turret travel. With a zero already known
            // (an earlier OpMode this power-up), keep the repeat nearest to it, so a turret left far
            // from forward is not mistaken for one near forward.
            double period = Math.toRadians(TurretAbsoluteConfig.repeatDegrees());
            angle += Math.rint((angle() - angle) / period) * period;
        }
        cancelHoming();
        setZero((int) Math.round(ticks() - angleToTicks(angle)));
        status = "Zeroed from absolute encoder";
        return true;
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
        if (hasAbsolute()) { stop(); return zeroFromAbsolute(); } // Re-read it; nothing moves.
        if (homeSwitch == null) { status = "No turretHome switch configured"; return false; }
        if (homed && TurretConfig.calibrated()) {
            // Re-home: stay inside the known cable limits.
            homing.start(now, ticks(), switchActive(),
                    zero + angleToTicks(TurretConfig.minAngle()), zero + angleToTicks(TurretConfig.maxAngle()));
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
            setZero((int) Math.round(homing.middleTicks() - angleToTicks(Math.toRadians(TurretHomingConfig.HOME_SWITCH_ANGLE_DEG))));
            stop();
            status = homing.message();
        } else if (homing.state() == HomingRoutine.State.FAILED) {
            stop();
            status = homing.message();
        } else {
            setPower(Math.max(-TurretHomingConfig.HOME_POWER, Math.min(TurretHomingConfig.HOME_POWER, power)));
        }
    }

    // ---------------------------------------------------------------- Motion

    public void stop() { setPower(0); }

    private void setPower(double value) {
        power = value;
        motor.setPower(value);
    }

    /** Open-loop power with soft limits. Refuses to move until homed and calibrated. */
    public void manual(double power) {
        trackSwitchPass();
        if (!homed || !TurretConfig.calibrated() || !Double.isFinite(power)) {
            stop();
            status = !homed ? notHomedReason() : "Needs calibration (TurretConfig limits)";
            return;
        }
        double angle = angle();
        if ((angle <= TurretConfig.minAngle() && power < 0) || (angle >= TurretConfig.maxAngle() && power > 0)) power = 0;
        setPower(Math.max(-TurretConfig.MAX_POWER, Math.min(TurretConfig.MAX_POWER, power)));
        status = "Manual";
    }

    /**
     * Bench testing only (turret off the robot). Same as {@link #manual} once homed and calibrated.
     * Before that it applies the power with NO soft limits, still capped at MAX_POWER, so the
     * turret can be turned to measure TICKS_PER_TURN and the cable limits. Never use on the robot.
     */
    public void benchPower(double power) {
        if (homed && TurretConfig.calibrated()) { manual(power); return; }
        double cap = Double.isFinite(TurretConfig.MAX_POWER) ? Math.max(0, Math.min(1, TurretConfig.MAX_POWER)) : 0;
        setPower(Double.isFinite(power) ? Math.max(-cap, Math.min(cap, power)) : 0);
        status = power == 0 ? "Bench: no soft limits (not homed/calibrated)" : "Bench manual, NO SOFT LIMITS";
    }

    /**
     * Drive toward {@code desired} (radians from robot forward). {@code targetRate} is how fast the
     * desired angle is moving, rad/s; pass minus the robot's turn rate.
     */
    public void aim(double desired, double targetRate) {
        if (!homed || !TurretConfig.calibrated()) {
            stop();
            lastError = Double.NaN;
            status = !homed ? notHomedReason() : "Needs calibration (TurretConfig limits)";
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
        double tolerance = TurretConfig.tolerance();
        double feedforward = Double.isFinite(targetRate) ? TurretConfig.KV * targetRate : 0;
        double power = TurretConfig.KP * error
                + TurretConfig.KS * Math.max(-1, Math.min(1, error / tolerance))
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
        if (!active && lastSwitch && homed && TurretHomingConfig.REHOME_ON_PASS && TurretHomingConfig.HOME_WINDOW_TICKS > 0) {
            double width = Math.abs(now - passEnterTicks);
            if (Math.abs(width - TurretHomingConfig.HOME_WINDOW_TICKS) <= TurretHomingConfig.HOME_WINDOW_TOLERANCE * TurretHomingConfig.HOME_WINDOW_TICKS) {
                double middle = (passEnterTicks + now) / 2.0;
                setZero((int) Math.round(middle - angleToTicks(Math.toRadians(TurretHomingConfig.HOME_SWITCH_ANGLE_DEG))));
            }
        }
        lastSwitch = active;
    }
}
