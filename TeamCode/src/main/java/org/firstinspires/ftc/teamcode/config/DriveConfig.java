package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * TeleOp driving (DriveAim). The defaults leave the driver's stick input unchanged. Read every loop.
 * Pedro AutoTune's drivetrain and localizer settings stay in pedro/Constants.
 */
@Config("Drivetrain")
public final class DriveConfig {
    private DriveConfig() { }

    /** Multiplier on the left stick (forward and strafe), 0 to 1. */
    public static double DRIVE_SPEED = 1.0;
    /** Multiplier on the right stick (turning), 0 to 1. */
    public static double TURN_SPEED = 1.0;
    /**
     * Largest change in each stick command per second (full stick = 1). 0 turns the limit off.
     * Example: 4 means 0 to full takes a quarter second.
     */
    public static double MAX_ACCEL = 0;

    // ---------------------------------------------------------------- Raw drive (Camera TeleOp, no Pedro)
    // Fixes for strafing, live from Slothboard. Find the right combination, then tell the code.
    /** Flips strafe direction. True matches No-Turret TeleOp, the mix that strafed correctly on 2026-12-11. */
    public static boolean RAW_INVERT_STRAFE = true;
    /** Strafing spins the robot instead: the left front and back motors are swapped in the configuration. */
    public static boolean RAW_SWAP_LEFT_FRONT_BACK = false;
    /** Same for the right side. */
    public static boolean RAW_SWAP_RIGHT_FRONT_BACK = false;
}
