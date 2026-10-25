package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;

/**
 * Last known Pedro pose, handed from AUTO to TELEOP. An autonomous OpMode should call
 * {@link #save} every loop; TeleOp uses it instead of the configured start pose.
 */
public final class PoseStorage {
    private PoseStorage() { }

    private static Pose pose;

    public static void save(Pose current) { pose = current; }
    public static Pose get() { return pose; }
    public static boolean has() { return pose != null; }
    public static void clear() { pose = null; }
}
