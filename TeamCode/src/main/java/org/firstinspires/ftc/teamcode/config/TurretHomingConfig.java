package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Turret limit-switch homing (REV magnetic limit switch "turretHome"). Read while homing runs,
 * so edits apply to the next homing sweep.
 */
@Config("Turret Homing")
public final class TurretHomingConfig {
    private TurretHomingConfig() { }

    /** Turret angle at the middle of the switch's active window. MEASURE. */
    public static double HOME_SWITCH_ANGLE_DEG = 0;
    /** Search counterclockwise (+1) or clockwise (-1) first: point it toward the switch. */
    public static int HOME_SEARCH_DIRECTION = 1;
    public static double HOME_POWER = 0.12;
    public static double HOME_SEARCH_RANGE_DEG = 60;
    /** MEASURE: ticks between switch on and off when crossing it. 0 skips the width check. */
    public static double HOME_WINDOW_TICKS = 0;
    public static double HOME_WINDOW_TOLERANCE = 0.2;
    public static double HOME_TIMEOUT_S = 8;
    public static double HOME_STALL_S = 0.3;
    public static int HOME_STALL_TICKS = 3;
    /** REV magnetic limit switches read false while the magnet is present. */
    public static boolean HOME_SWITCH_ACTIVE_LOW = true;
    /**
     * Reuse the encoder zero from the previous OpMode. With a switch this only happens once
     * HOME_WINDOW_TICKS is measured, so the switch can confirm the zero is still right.
     */
    public static boolean KEEP_HOME_BETWEEN_OPMODES = true;
    /** Re-zero whenever the turret crosses the whole switch window. Needs HOME_WINDOW_TICKS. */
    public static boolean REHOME_ON_PASS = false;
}
