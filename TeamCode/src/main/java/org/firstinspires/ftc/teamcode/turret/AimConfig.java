package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.dashboard.config.Config;

/**
 * Alliance, start pose and field (HIVE) geometry. Turret control is in config/TurretConfig,
 * homing in config/TurretHomingConfig and the Limelight in config/VisionConfig.
 *
 * Units: inches and seconds. Angles a person types in end in _DEG and are degrees; everything the
 * code passes around internally is radians.
 *
 * Field positions use the official FTC field frame: origin at field center, +X toward the
 * audience, +Y from the red wall toward the blue wall, heading measured counterclockwise from +X.
 * {@link FieldFrame} converts to and from Pedro's frame.
 *
 * Values marked MEASURE are placeholders. NaN values deliberately keep the turret from moving.
 */
@Config("Field & Alliance")
public final class AimConfig {
    private AimConfig() { }

    // ---------------------------------------------------------------- Alliance and start
    public static boolean BLUE_ALLIANCE = false;

    /**
     * Which CELL of each HIVE is raised (scorable) when the match starts. VERIFY at the field: the
     * manual (section 10.3.1) only says the CELL pointing toward a FLOWER starts tilted down.
     */
    public static boolean RED_START_AUDIENCE_RAISED = true;
    public static boolean BLUE_START_AUDIENCE_RAISED = false;

    /**
     * MEASURE: robot start pose in the FTC frame (inches, degrees). NaN disables aiming.
     * RED is a TEST pose for now: 48 in straight behind the red audience CELL aim point
     * (15.767, -12.75), facing it. Replace with the real match start pose.
     */
    public static double RED_START_X = -32.233, RED_START_Y = -12.75, RED_START_HEADING_DEG = 0;
    public static double BLUE_START_X = Double.NaN, BLUE_START_Y = Double.NaN, BLUE_START_HEADING_DEG = Double.NaN;

    // ---------------------------------------------------------------- HIVE geometry
    // Nominal values derived from manual TU06 figures 9-8 to 9-10. MEASURE on the real field: the
    // vision test OpMode prints where the camera sees each tag row in FTC coordinates.

    /** Sideways distance of each alliance HIVE from the field's X axis. Red is on the -Y side. */
    public static double HIVE_OFFSET_Y = 12.75;
    /** Horizontal distance from the HIVE pivot to the raised CELL's opening center: the aim point. */
    public static double CELL_AIM_REACH = 15.767;
    /**
     * Horizontal distance from the HIVE pivot to the center of the raised CELL's AprilTag row, which
     * is the point the camera actually measures. Defaults to the aim point until measured.
     */
    public static double CELL_TAG_REACH = 15.767;

    /** First tag ID of a CELL's 4-tag cluster (manual section 9.9). */
    public static int firstTag(boolean audienceCell) {
        return BLUE_ALLIANCE ? (audienceCell ? 38 : 42) : (audienceCell ? 34 : 30);
    }

    /** Cluster member X offsets from the FTC SDK 12 BIOBUZZ tag library, inches, by ID - base. */
    public static final double[] CLUSTER_MEMBER_X = {-6.5, -2.75, 2.75, 6.5};

    public static double goalX(boolean audienceCell, boolean tagRow) {
        double reach = tagRow ? CELL_TAG_REACH : CELL_AIM_REACH;
        return audienceCell ? reach : -reach;
    }

    public static double goalY() { return BLUE_ALLIANCE ? HIVE_OFFSET_Y : -HIVE_OFFSET_Y; }

    public static boolean startAudienceRaised() {
        return BLUE_ALLIANCE ? BLUE_START_AUDIENCE_RAISED : RED_START_AUDIENCE_RAISED;
    }

    // ---------------------------------------------------------------- Derived helpers
    public static boolean startPoseSet() {
        return BLUE_ALLIANCE
                ? Double.isFinite(BLUE_START_X + BLUE_START_Y + BLUE_START_HEADING_DEG)
                : Double.isFinite(RED_START_X + RED_START_Y + RED_START_HEADING_DEG);
    }

    public static double startX() { return BLUE_ALLIANCE ? BLUE_START_X : RED_START_X; }
    public static double startY() { return BLUE_ALLIANCE ? BLUE_START_Y : RED_START_Y; }
    public static double startHeading() {
        return Math.toRadians(BLUE_ALLIANCE ? BLUE_START_HEADING_DEG : RED_START_HEADING_DEG);
    }
}
