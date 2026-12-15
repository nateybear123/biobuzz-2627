package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Flywheel speed control. All velocities are ENCODER TICKS PER SECOND, not RPM.
 *
 * The VELOCITY_* coefficients are the hub's built-in velocity PIDF (RUN_USING_ENCODER). NaN means
 * "keep the motor's defaults": the first OpMode reads the defaults into these fields so Slothboard
 * shows them, and any later change is sent to the hub on the next loop.
 */
@Config("Shooter")
public final class ShooterConfig {
    private ShooterConfig() { }

    public static double VELOCITY_P = Double.NaN;
    public static double VELOCITY_I = Double.NaN;
    public static double VELOCITY_D = Double.NaN;
    public static double VELOCITY_F = Double.NaN;

    /** At-speed window for READY TO SHOOT, ticks/s. */
    public static double SPEED_TOLERANCE = 200.0;
    /** TeleOp target when the distance to the goal is unknown, ticks/s. */
    public static double FALLBACK_VELOCITY = 1500.0;

    /** Opt in after measuring scoring shots in Shot Tuning. Copy final live values here. */
    public static boolean USE_LINEAR_REGRESSION = false;
    public static double REGRESSION_SLOPE = Double.NaN;
    public static double REGRESSION_INTERCEPT = Double.NaN;
    public static double REGRESSION_MIN_DISTANCE = Double.NaN;
    public static double REGRESSION_MAX_DISTANCE = Double.NaN;

    /**
     * {distance in inches from turret pivot to CELL opening, velocity in ticks/s}. Linear
     * interpolation, clamped at both ends. PLACEHOLDER POINTS: run "Shot Tuning", record a
     * velocity that scores from 4-6 distances across your shooting range, and replace these.
     */
    public static double[][] SHOT_TABLE = {
            {36, 1300},
            {60, 1500},
            {84, 1700},
            {108, 1900},
            {132, 2100},
    };
}
