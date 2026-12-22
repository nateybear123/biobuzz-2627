package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Turret mechanics and the position controller ({@code TurretAxis.aim}). Read every loop, so
 * Slothboard edits apply immediately, except REVERSE_MOTOR (applied when an OpMode starts).
 *
 * Angles a person types end in _DEG; positive is counterclockwise. Zero is barrel at robot forward.
 * Values marked MEASURE are placeholders; NaN limits keep the turret from moving.
 */
@Config("Turret")
public final class TurretConfig {
    private TurretConfig() { }

    // ---------------------------------------------------------------- Mechanics
    /** MEASURE: turret pivot position relative to the robot pose reference point, inches. */
    public static double PIVOT_FORWARD = 0, PIVOT_LEFT = 0;
    /** Measured over one full turn on the bench. Nominal: goBILDA 435 RPM (384.5 ticks/rev) * 25/7 = 1373. */
    public static double TICKS_PER_TURN = 1370;
    /**
     * Makes positive power (and, together with it, increasing ticks) turn the turret
     * counterclockwise. It flips both at once, so it cannot fix an encoder that disagrees with the
     * motor; that needs rewiring. Applied when the OpMode initializes.
     */
    public static boolean REVERSE_MOTOR = false;
    /**
     * Cable-safe travel, measured on the robot with Turret Limits (2026-12-13). More than one full
     * turn, so the same direction can be reached two ways; the aim code picks the one in range.
     */
    public static double MIN_ANGLE_DEG = -115, MAX_ANGLE_DEG = 391;

    // ---------------------------------------------------------------- Controller
    /** Power per radian of error. */
    public static double KP = 0.8;
    /** Static friction feedforward, faded in over TOLERANCE_DEG so it cannot chatter. */
    public static double KS = 0.05;
    /**
     * Integral gain, power per radian-second of error. Builds power until the turret actually reaches
     * its target; plain KP + KS can stop several degrees short against friction or cable pull.
     * 0 = off (the behavior before 2026-12-20). The Turret Limits OpMode holds with 4.
     */
    public static double KI = 3.5;
    /** Largest power the integral may add. */
    public static double I_MAX = 0.3;
    /** Power per rad/s of target rate. About 1 / (turret free speed in rad/s). */
    public static double KV = 0.07;
    /** Power limit for closed-loop and manual control. */
    public static double MAX_POWER = 0.5;
    public static double TOLERANCE_DEG = 1.0;
    /** Aim error allowed for {@code readyToShoot}. */
    public static double READY_TOLERANCE_DEG = 2.0;
    /** Constant bearing trim, positive = counterclockwise. Use only after the geometry is right. */
    public static double AIM_TRIM_DEG = 0;
    /** Operator right-stick power at full deflection (still capped by MAX_POWER). */
    public static double MANUAL_POWER = 1;

    // ---------------------------------------------------------------- Derived helpers
    public static double minAngle() { return Math.toRadians(MIN_ANGLE_DEG); }
    public static double maxAngle() { return Math.toRadians(MAX_ANGLE_DEG); }
    public static double tolerance() { return Math.toRadians(TOLERANCE_DEG); }

    /** True when the turret may move under closed-loop or manual control. */
    public static boolean calibrated() {
        return Double.isFinite(TICKS_PER_TURN) && TICKS_PER_TURN > 0
                && Double.isFinite(MIN_ANGLE_DEG) && Double.isFinite(MAX_ANGLE_DEG)
                && MIN_ANGLE_DEG <= 0 && MAX_ANGLE_DEG >= 0 && MIN_ANGLE_DEG < MAX_ANGLE_DEG
                && Double.isFinite(KP) && KP > 0
                && Double.isFinite(MAX_POWER) && MAX_POWER > 0 && MAX_POWER <= 1;
    }
}
