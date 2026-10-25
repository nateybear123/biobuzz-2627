package org.firstinspires.ftc.teamcode.turret;

/**
 * Every turret, field and camera calibration value in one place.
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

    /** MEASURE: robot start pose in the FTC frame (inches, degrees). NaN disables aiming. */
    public static double RED_START_X = Double.NaN, RED_START_Y = Double.NaN, RED_START_HEADING_DEG = Double.NaN;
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

    // ---------------------------------------------------------------- Turret mechanics
    /** MEASURE: turret pivot position relative to the robot pose reference point. */
    public static double PIVOT_FORWARD = 0, PIVOT_LEFT = 0;
    /** goBILDA 435 RPM (384.5 ticks/rev) through a nominal 25:7 reduction. MEASURE one full turn. */
    public static double TICKS_PER_TURN = 384.5 * 25.0 / 7.0;
    /**
     * Makes positive power (and, together with it, increasing ticks) turn the turret
     * counterclockwise. It flips both at once, so it cannot fix an encoder that disagrees with the
     * motor; that needs rewiring.
     */
    public static boolean REVERSE_MOTOR = false;
    /** MEASURE: cable-safe travel, with margin. Zero is barrel pointing at robot forward. */
    public static double MIN_ANGLE_DEG = Double.NaN, MAX_ANGLE_DEG = Double.NaN;

    // ---------------------------------------------------------------- Turret control
    /** Power per radian of error. */
    public static double KP = 0.8;
    /** Static friction feedforward, faded in over TOLERANCE_DEG so it cannot chatter. */
    public static double KS = 0.05;
    /** Power per rad/s of target rate. About 1 / (turret free speed in rad/s). */
    public static double KV = 0.07;
    public static double MAX_POWER = 0.5;
    public static double TOLERANCE_DEG = 1.0;
    /** Aim error allowed for {@code readyToShoot}. */
    public static double READY_TOLERANCE_DEG = 2.0;
    /** Constant bearing trim, positive = counterclockwise. Use only after the geometry is right. */
    public static double AIM_TRIM_DEG = 0;

    // ---------------------------------------------------------------- Homing (REV magnetic limit switch)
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

    // ---------------------------------------------------------------- Limelight
    public static int PIPELINE = 0;
    /**
     * Set true once the camera pose below is measured and "Seen tag row" matches the field in the
     * vision test. Until then the camera only detects HIVE tips and does not move the aim.
     */
    public static boolean CAMERA_CALIBRATED = false;
    /** MEASURE: camera tilt up (positive) and yaw left (positive) relative to the barrel. */
    public static double CAMERA_PITCH_DEG = 0, CAMERA_YAW_DEG = 0;
    /** MEASURE: camera lens position relative to the turret pivot. */
    public static double CAMERA_FORWARD = 0, CAMERA_LEFT = 0;
    public static long MAX_FRAME_AGE_MS = 150;
    public static double MIN_TAG_RANGE = 12, MAX_TAG_RANGE = 200;
    /** Two tags closer than this horizontally in the image do not vote on orientation. */
    public static double UPRIGHT_MIN_TX_DEG = 1.5;
    /** The FTC tech tip says the raised CELL's cluster reads upright. Flip if testing disagrees. */
    public static boolean UPRIGHT_MEANS_RAISED = true;

    // ---------------------------------------------------------------- Camera + odometry fusion
    /** Fraction of the measured odometry error applied per accepted camera frame. */
    public static double FUSION_GAIN = 0.2;
    public static double SINGLE_TAG_GAIN_SCALE = 0.5;
    /** Single-tag frames are fused only this soon after the CELL was seen raised with 2+ tags. */
    public static double SINGLE_TAG_TRUST_S = 0.5;
    public static double MAX_CORRECTION = 12;
    /** A frame disagreeing with the current correction by more than this needs confirmation. */
    public static double REJECT_INNOVATION = 10;
    public static int JUMP_CONFIRM_FRAMES = 3;
    /** Without camera updates, the correction halves every this many seconds. */
    public static double CORRECTION_HALF_LIFE_S = 2.0;
    /** Ignore frames captured while the robot or turret spins faster than this. */
    public static double MAX_FUSION_RATE_DEG = 90;
    public static double LOCK_TIMEOUT_S = 0.25;
    public static double POSE_HISTORY_S = 0.5;

    // ---------------------------------------------------------------- CELL switching
    public static double SWITCH_CONFIRM_S = 0.4;
    public static double MANUAL_HOLD_S = 2.0;
    public static double AUTO_HOLD_S = 1.5;

    // ---------------------------------------------------------------- Derived helpers
    public static double minAngle() { return Math.toRadians(MIN_ANGLE_DEG); }
    public static double maxAngle() { return Math.toRadians(MAX_ANGLE_DEG); }
    public static double tolerance() { return Math.toRadians(TOLERANCE_DEG); }

    /** True when the turret may move under closed-loop or manual control. */
    public static boolean calibrated() {
        return Double.isFinite(TICKS_PER_TURN) && TICKS_PER_TURN > 0
                && Double.isFinite(MIN_ANGLE_DEG) && Double.isFinite(MAX_ANGLE_DEG)
                && MIN_ANGLE_DEG <= 0 && MAX_ANGLE_DEG >= 0 && MIN_ANGLE_DEG < MAX_ANGLE_DEG
                && Double.isFinite(KP) && KP > 0
                && Double.isFinite(MAX_POWER) && MAX_POWER > 0 && MAX_POWER <= 1;
    }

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
