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

    // Tuned 2026-12-17: F = 32767 / ~2440 ticks/s at full power; P raised so balls 2-4 hold speed.
    public static double VELOCITY_P = 12;
    public static double VELOCITY_I = 3;
    public static double VELOCITY_D = Double.NaN;
    public static double VELOCITY_F = 13.4290983607;

    /**
     * Scale the PIDF by NOMINAL_VOLTAGE / battery volts so spin-up and recovery do not depend on
     * battery charge. The VELOCITY_* values above are then the gains at NOMINAL_VOLTAGE.
     */
    public static boolean VOLTAGE_COMPENSATION = true;
    public static double NOMINAL_VOLTAGE = 12.0;

    /**
     * At-speed window for READY TO SHOOT, ticks/s. Was 200: the first ball of a volley fired while
     * the flywheel was still overshooting after spin-up. Later balls do not wait for it (the blocker
     * stays open), so this only times the first ball.
     */
    public static double SPEED_TOLERANCE = 80.0;
    /** The speed must stay inside SPEED_TOLERANCE this long before READY, seconds. */
    public static double AT_SPEED_SETTLE_S = 0.15;
    /**
     * Later balls of a volley: add LAST_BALL_BOOST ticks/s once the blocker has been open
     * LAST_BALL_BOOST_AFTER_S seconds in this volley (no ball sensors, so it is timed). Tuned
     * 2026-12-17 with F/P above: 0.3 s is about one ball in, so ball 1 shoots at the fitted speed
     * and balls 2-4 get the boost to make up for the flywheel dipping. 0 boost = off.
     */
    public static double LAST_BALL_BOOST = 60;
    public static double LAST_BALL_BOOST_AFTER_S = 0.25;
    /**
     * TeleOp: added to the speed for the FIRST ball (until the boost starts), ticks/s. Negative =
     * ball 1 slower. The flywheel waits at this speed, so ball 1 leaves at it.
     */
    public static double FIRST_BALL_OFFSET = 0;
    /** Blocker closed this long ends the volley and resets the boost timer, seconds. */
    public static double VOLLEY_GAP_S = 0.5;
    /** TeleOp: gamepad2 rumbles while the flywheel is on, 0..1 (0 = no rumble). */
    public static double FLYWHEEL_RUMBLE = 0.3;
    /** TeleOp: gamepad1 rumbles while the intake is on (or reversing), 0..1 (0 = no rumble). */
    public static double INTAKE_RUMBLE = 0.3;

    /** TeleOp target when the distance to the goal is unknown, ticks/s. */
    public static double FALLBACK_VELOCITY = 1500.0;

    /** Opt in after measuring scoring shots in Shot Tuning. Copy final live values here. */
    // Shot Tuning fit, 2026-12-17 (after the turret FORWARD_DEG fix): ticks/s = 7.391915 * inches + 1216.001040.
    // The measured range was lost (robot power-cycled before it was copied), so MIN/MAX_DISTANCE are an
    // estimate of the realistic shooting range: the field allows roughly 30-110 in from a CELL. Narrow
    // them to the closest/farthest distances you actually tested; outside them the speed is held.
    // REGRESSION_* is the FAR CELL line; AUDIENCE_REGRESSION_* below is the AUDIENCE CELL line.
    // Shot Tuning's "apply fit" writes the line of whichever CELL is targeted; Shot Tuning Far
    // always writes the FAR line (REGRESSION_*).
    public static boolean USE_LINEAR_REGRESSION = true;
    public static double REGRESSION_SLOPE = 6.824893;
    // Fit intercept 1216.001040 lowered by 10 so ball 1 is not fast; LAST_BALL_BOOST +10 keeps balls 2-4 the same.
    public static double REGRESSION_INTERCEPT = 1233.189904;
    public static double REGRESSION_MIN_DISTANCE = 30;
    public static double REGRESSION_MAX_DISTANCE = 110;
    // AUDIENCE CELL, Shot Tuning 2026-12-19: 4 samples 29.3-48.5 in, R^2 0.585, RMSE 24.7 ticks/s.
    // Beyond 48.5 in it is extrapolated; MAX stays 110 so long shots still speed up.
    public static double AUDIENCE_REGRESSION_SLOPE = 3.814122;
    public static double AUDIENCE_REGRESSION_INTERCEPT = 1428.16383;
    public static double AUDIENCE_REGRESSION_MIN_DISTANCE = 29.3;
    public static double AUDIENCE_REGRESSION_MAX_DISTANCE = 110;

    /**
     * {distance in inches from turret pivot to CELL opening, velocity in ticks/s}. Linear
     * interpolation, clamped at both ends. PLACEHOLDER POINTS: run "Shot Tuning", record a
     * velocity that scores from 4-6 distances across your shooting range, and replace these.
     */
    public static double[][] SHOT_TABLE = {
//            {36, 1300},
//            {60, 1500},
//            {84, 1700},
//            {108, 1900},
//            {132, 2100},
            {39.669, 1500.000},
            {49.108, 1560.000},
            {46.087, 1560.000},
    };
}
