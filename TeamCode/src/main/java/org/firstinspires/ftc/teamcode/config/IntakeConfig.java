package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Intake roller and FLOWER pulley. Read every loop unless noted. */
@Config("Intake")
public final class IntakeConfig {
    private IntakeConfig() { }

    /** Intake power (0 to 1) when each OpMode starts. No encoder: open-loop power. */
    public static double DEFAULT_SPEED = 1;
    /**
     * Flips which way "intake on" spins (applied when an OpMode starts). True since 2026-12-14:
     * RED auto spun the intake outward. Affects every OpMode, including feeding into the flywheel.
     */
    public static boolean REVERSE_MOTOR = true;
    /** Operator D-pad up/down change in intake power. */
    public static double SPEED_STEP = 0.1;

    /**
     * Master switch for the FLOWER pulley. false = NO flower servo is ever sent a position, by any
     * OpMode (robot code, Flower Pulley Test, Flower Pulley Up). The servos stay unpowered, so the
     * paddle is held only by friction. Off since 2026-12-20 (asked for at the event).
     */
    public static boolean FLOWER_ENABLED = true;
    /**
     * FLOWER pulley servo 1 ("flowerIntakePulley") positions (0 to 1, five-turn positional servo),
     * measured with the Flower Pulley Test. UP is stowed and must keep the robot inside its 18-inch
     * starting size.
     */
    public static double FLOWER_DOWN_POSITION = 0.30;
    public static double FLOWER_UP_POSITION = 0.2;
    /**
     * Servo 2 ("flowerIntakePulley2", other side) has its OWN up and down positions: measure them
     * with the Flower Pulley Test with only servo 2 selected, so its side of the paddle ends exactly
     * where servo 1 puts the other side. A mirrored servo simply has its numbers the other way round.
     * These start as what the old mirror + trim (-0.4) setting sent. DOWN is at the very end of the
     * servo's range (0.00), so it may not be reaching: MEASURE both before trusting them.
     */
    public static double FLOWER_2_UP_POSITION = 0.2;
    public static double FLOWER_2_DOWN_POSITION = 0.31;
    /** false = servo 2 is never commanded (servo 1 works alone). Read every loop. */
    public static boolean FLOWER_2_ENABLED = true;
    /**
     * Time for a full up <-> down sweep, seconds. Both servos follow the same sweep, so they move
     * together. It only works if it is slower than the slower servo: if one side still leads, raise
     * it. 0 = no sweep (each servo runs at its own top speed). The first move of an OpMode is not swept.
     */
    public static double FLOWER_MOVE_S = 0.6;
}
