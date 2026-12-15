package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Limelight placement, tag filtering, camera + odometry fusion and automatic CELL switching. Read
 * on every frame, so Slothboard edits apply immediately, except PIPELINE (selected when the
 * OpMode initializes; switching pipelines takes hundreds of milliseconds).
 */
@Config("Vision")
public final class VisionConfig {
    private VisionConfig() { }

    // ---------------------------------------------------------------- Limelight
    public static int PIPELINE = 0;
    /**
     * Camera TeleOp only: when none of this alliance's CELL tags (red 30-37, blue 38-45) are in
     * view, track whatever tags are visible. Only for testing with stray printed tags: on a field it
     * makes the turret jump to the other alliance's HIVE.
     */
    public static boolean TRACK_ANY_TAG = false;
    /**
     * Set true once the camera pose below is measured and "Seen tag row" matches the field in the
     * vision test. Until then the camera only detects HIVE tips and does not move the aim.
     */
    public static boolean CAMERA_CALIBRATED = true;
    /** MEASURE: camera tilt up (positive) and yaw left (positive) relative to the barrel. */
    public static double CAMERA_PITCH_DEG = 39, CAMERA_YAW_DEG = -5;
    /** MEASURE: camera lens position relative to the turret pivot, inches. */
    public static double CAMERA_FORWARD = -4, CAMERA_LEFT = 0;

    // ---------------------------------------------------------------- Frame and tag filtering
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
    /** Largest aim-point correction, inches. */
    public static double MAX_CORRECTION = 12;
    /** A frame disagreeing with the current correction by more than this (inches) needs confirmation. */
    public static double REJECT_INNOVATION = 10;
    public static int JUMP_CONFIRM_FRAMES = 3;
    /** Without camera updates, the correction halves every this many seconds. */
    public static double CORRECTION_HALF_LIFE_S = 2.0;
    /** Ignore frames captured while the robot or turret spins faster than this. */
    public static double MAX_FUSION_RATE_DEG = 90;
    /** "Vision locked" lasts this long after the last accepted frame. */
    public static double LOCK_TIMEOUT_S = 0.25;
    /** Pose history kept to match frames to the pose at capture time. */
    public static double POSE_HISTORY_S = 0.5;

    // ---------------------------------------------------------------- CELL switching
    public static double SWITCH_CONFIRM_S = 0.4;
    public static double MANUAL_HOLD_S = 2.0;
    public static double AUTO_HOLD_S = 1.5;
}
