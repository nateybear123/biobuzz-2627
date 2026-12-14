package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Settings for the "Turret + Flywheel Bench" OpMode only. Read every loop. */
@Config("Turret Bench")
public final class TurretBenchConfig {
    private TurretBenchConfig() { }

    /** Angle the turret holds in HOLD ANGLE mode, degrees, counterclockwise from forward. */
    public static double TARGET_DEG = 0;
    /** Bumper step for TARGET_DEG, degrees. */
    public static double TARGET_STEP_DEG = 15;

    // ---------------------------------------------------------------- Turret Limits OpMode
    /** D-pad up/down step, degrees. */
    public static double FINE_STEP_DEG = 1;
    /**
     * Integral gain (power per radian-second of error). Builds up power until the turret actually
     * reaches the target, which plain KP + KS cannot do against friction. 0 turns it off.
     */
    public static double HOLD_KI = 4;
    /** Largest power the integral may add. */
    public static double HOLD_I_MAX = 0.3;
    /** Within this the turret counts as on target, degrees. */
    public static double ON_TARGET_DEG = 0.5;
    /** Safety margin taken off each recorded cable limit for the suggested TurretConfig values, degrees. */
    public static double LIMIT_MARGIN_DEG = 10;
    /**
     * Soft limits used by the bench OpModes only while TurretConfig's real limits are still NaN
     * (Slothboard cannot edit a NaN field). Removed again when the bench OpMode stops.
     */
    public static double BENCH_MIN_ANGLE_DEG = -90, BENCH_MAX_ANGLE_DEG = 90;
    /** Flywheel velocity when first switched on, ticks/s. */
    public static double FLYWHEEL_START_VELOCITY = 1500;
    /** D-pad up/down change in flywheel velocity, ticks/s. */
    public static double FLYWHEEL_STEP = 50;
    /** Highest velocity the D-pad will set, ticks/s. */
    public static double FLYWHEEL_MAX_VELOCITY = 3000;
}
