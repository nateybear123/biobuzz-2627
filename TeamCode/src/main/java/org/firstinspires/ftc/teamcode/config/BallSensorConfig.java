package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Distance sensor that sees the 4th ball in the intake, and the two indicator lights. */
@Config("Ball Sensor")
public final class BallSensorConfig {
    private BallSensorConfig() { }

    /** A reading closer than this (inches) means a ball is in front of the sensor. Set it from Distance Sensor Test. */
    public static double DETECT_IN = 3.0;
    /** Ball seen this long without a break: 4 balls held, seconds. */
    public static double FULL_AFTER_S = 0.25;
    /** No ball seen this long without a break: all shot, seconds. */
    public static double EMPTY_AFTER_S = 1.0;
    /** Indicator light servo positions (goBILDA RGB light). Find exact colors with Indicator Light Test. */
    public static double GREEN_POSITION = 0.46;
    public static double PINK_POSITION = 0.722;
    /** INIT: both lights fade back and forth between these two blues, one full cycle every INIT_FADE_S seconds. */
    public static double INIT_LIGHT_BLUE_POSITION = 0.585;
    public static double INIT_DARK_BLUE_POSITION = 0.64;
    public static double INIT_FADE_S = 2.0;
    /** Autonomous INIT: red = initialization failed, yellow = turret not homed/calibrated; ready shows the blue fade above. */
    public static double INIT_FAILED_POSITION = 0.277;
    public static double INIT_TURRET_POSITION = 0.388;
    /** Pink <-> green change sweeps the color over this long, seconds (0 = instant). */
    public static double FADE_S = 0.6;

    /**
     * Brake lights: while the robot is slowing down, the lights switch to a darker-looking shade of
     * their color (the light has no brightness control, only color). Find shades with Indicator Light Test.
     */
    public static boolean BRAKE_LIGHTS = true;
    public static double BRAKE_GREEN_POSITION = 0.5;
    public static double BRAKE_PINK_POSITION = 0.712;
    /** Slowing at least this much counts as braking, in/s per second. */
    public static double BRAKE_DECEL_IN_S2 = 20;
    /** No brake light below this speed, in/s. */
    public static double BRAKE_MIN_SPEED_IN_S = 6;
    /** Speed smoothing, seconds (odometry velocity is noisy). */
    public static double BRAKE_SMOOTH_S = 0.08;
    /** Brake light stays on this long after braking stops, seconds. */
    public static double BRAKE_HOLD_S = 0.5;
}
