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
}
