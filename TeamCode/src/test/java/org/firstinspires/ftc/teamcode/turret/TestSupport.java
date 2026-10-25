package org.firstinspires.ftc.teamcode.turret;

import java.util.ArrayList;
import java.util.List;

/** Resets AimConfig between tests and builds synthetic Limelight detections. */
final class TestSupport {
    private TestSupport() { }

    static void resetConfig() {
        AimConfig.BLUE_ALLIANCE = false;
        AimConfig.RED_START_AUDIENCE_RAISED = true;
        AimConfig.BLUE_START_AUDIENCE_RAISED = false;
        AimConfig.HIVE_OFFSET_Y = 12.75;
        AimConfig.CELL_AIM_REACH = 15.767;
        AimConfig.CELL_TAG_REACH = 15.767;
        AimConfig.PIVOT_FORWARD = 0;
        AimConfig.PIVOT_LEFT = 0;
        AimConfig.TICKS_PER_TURN = 384.5 * 25.0 / 7.0;
        AimConfig.MIN_ANGLE_DEG = -170;
        AimConfig.MAX_ANGLE_DEG = 170;
        AimConfig.KP = 0.8;
        AimConfig.MAX_POWER = 0.5;
        AimConfig.AIM_TRIM_DEG = 0;
        AimConfig.CAMERA_PITCH_DEG = 0;
        AimConfig.CAMERA_YAW_DEG = 0;
        AimConfig.CAMERA_FORWARD = 0;
        AimConfig.CAMERA_LEFT = 0;
        AimConfig.MIN_TAG_RANGE = 12;
        AimConfig.MAX_TAG_RANGE = 200;
        AimConfig.UPRIGHT_MIN_TX_DEG = 1.5;
        AimConfig.UPRIGHT_MEANS_RAISED = true;
        AimConfig.FUSION_GAIN = 0.2;
        AimConfig.SINGLE_TAG_GAIN_SCALE = 0.5;
        AimConfig.SINGLE_TAG_TRUST_S = 0.5;
        AimConfig.CAMERA_CALIBRATED = false;
        AimConfig.MAX_CORRECTION = 12;
        AimConfig.REJECT_INNOVATION = 10;
        AimConfig.JUMP_CONFIRM_FRAMES = 3;
        AimConfig.CORRECTION_HALF_LIFE_S = 2.0;
        AimConfig.MAX_FUSION_RATE_DEG = 90;
        AimConfig.LOCK_TIMEOUT_S = 0.25;
        AimConfig.POSE_HISTORY_S = 0.5;
        AimConfig.SWITCH_CONFIRM_S = 0.4;
        AimConfig.MANUAL_HOLD_S = 2.0;
        AimConfig.AUTO_HOLD_S = 1.5;
        AimConfig.HOME_SWITCH_ANGLE_DEG = 0;
        AimConfig.HOME_SEARCH_DIRECTION = 1;
        AimConfig.HOME_POWER = 0.12;
        AimConfig.HOME_SEARCH_RANGE_DEG = 60;
        AimConfig.HOME_WINDOW_TICKS = 0;
        AimConfig.HOME_WINDOW_TOLERANCE = 0.2;
        AimConfig.HOME_TIMEOUT_S = 6;
        AimConfig.HOME_STALL_S = 0.3;
        AimConfig.HOME_STALL_TICKS = 3;
    }

    /**
     * Tags of one cluster whose tag-row center sits at turret-frame (forward, left, up). The row
     * runs along unit direction (dirF, dirL) for increasing member offset. Pitch is the camera's
     * configured upward tilt; the camera sits at the pivot with zero yaw.
     */
    static List<TagSample> cluster(int firstId, int[] members, double forward, double left, double up,
                                   double dirF, double dirL) {
        double pitch = Math.toRadians(AimConfig.CAMERA_PITCH_DEG);
        List<TagSample> tags = new ArrayList<>();
        for (int member : members) {
            double m = AimConfig.CLUSTER_MEMBER_X[member];
            double f = forward + m * dirF, l = left + m * dirL;
            double camF = f * Math.cos(pitch) + up * Math.sin(pitch);
            double camU = -f * Math.sin(pitch) + up * Math.cos(pitch);
            double right = -l, down = -camU;
            tags.add(new TagSample(firstId + member, right, down, camF, Math.toDegrees(Math.atan2(right, camF))));
        }
        return tags;
    }

    /** Unit vector pointing to the camera's right of the line of sight to (forward, left). */
    static double[] rightOf(double forward, double left) {
        double r = Math.hypot(forward, left);
        return new double[]{left / r, -forward / r};
    }
}
