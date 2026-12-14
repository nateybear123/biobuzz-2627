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
     * FLOWER pulley servo positions (0 to 1, five-turn positional servo), measured with the Flower
     * Pulley Test. UP is stowed and must keep the robot inside its 18-inch starting size.
     */
    public static double FLOWER_DOWN_POSITION = 0.56;
    public static double FLOWER_UP_POSITION = 0.16;
}
