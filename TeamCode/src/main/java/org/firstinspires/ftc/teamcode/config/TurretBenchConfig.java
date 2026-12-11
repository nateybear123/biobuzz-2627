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
    /** Flywheel velocity when first switched on, ticks/s. */
    public static double FLYWHEEL_START_VELOCITY = 1500;
    /** D-pad up/down change in flywheel velocity, ticks/s. */
    public static double FLYWHEEL_STEP = 50;
    /** Highest velocity the D-pad will set, ticks/s. */
    public static double FLYWHEEL_MAX_VELOCITY = 3000;
}
