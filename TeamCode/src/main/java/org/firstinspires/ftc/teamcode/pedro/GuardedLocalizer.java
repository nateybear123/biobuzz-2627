package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Map;

/**
 * Hides failed Pinpoint reads from Pedro.
 *
 * When an I2C read fails (loose cable, static), the SDK hands the Pinpoint driver a block of zeros
 * and the driver accepts it, so for that loop the robot "is" at (0, 0) facing 0 with zero velocity.
 * Mid-path Pedro then steers hard for a pose that is not real. Seen 2026-12-20: two failed reads
 * 4.2 s into Modular Auto ("Error communicating with I2C device(s) 'pinpoint'"), and South To North
 * took 6.5 s instead of 3.8 s.
 *
 * A reading that is exactly zero in all six values, while the last good pose is somewhere else, is
 * treated as a failed read: the last good pose and velocity are kept. After MAX_MASKED such reads
 * in a row the zeros are passed through, so a Pinpoint that has really stopped answering still
 * shows up (INIT re-applies the start pose and warns). This does not fix the cable.
 */
public final class GuardedLocalizer implements Localizer {
    /** Failed reads hidden in a row before the zeros are passed through. */
    public static final int MAX_MASKED = 5;
    /** A zero reading this close to the last good pose is not a jump and is accepted (in, rad). */
    private static final double NEAR_IN = 1.0, NEAR_RAD = Math.toRadians(2.0);

    /** Failed reads hidden since the Robot Controller app started, for telemetry. */
    private static int rejected;

    private final Localizer inner;
    private MotionState good;
    private int masked;

    public GuardedLocalizer(Localizer inner) {
        this.inner = inner;
        good = inner.state();
    }

    public static int rejectedReads() { return rejected; }

    @Override
    public void update() {
        inner.update();
        MotionState read = inner.state();
        if (good != null && masked < MAX_MASKED && allZero(read) && !nearZero(good.pose())) {
            masked++;
            rejected++;
            try {
                RobotLog.ww("Pinpoint", "Failed read (all zeros) ignored, kept %s; %d in a row, %d total",
                        good.pose(), masked, rejected);
            } catch (RuntimeException | LinkageError ignored) {
                // Logging must never stop the drive.
            }
            return;
        }
        masked = 0;
        good = read;
    }

    private static boolean allZero(MotionState s) {
        if (s == null) return false;
        Pose p = s.pose();
        Velocity v = s.velocity();
        return p.x() == 0 && p.y() == 0 && p.heading() == 0 && v.vx == 0 && v.vy == 0 && v.omega == 0;
    }

    private static boolean nearZero(Pose p) {
        double turn = Math.abs(Math.atan2(Math.sin(p.heading()), Math.cos(p.heading())));
        return Math.hypot(p.x(), p.y()) <= NEAR_IN && turn <= NEAR_RAD;
    }

    @Override
    public void setPose(Pose pose) {
        inner.setPose(pose);
        good = inner.state();
        masked = 0;
    }

    @Override
    public MotionState state() { return good != null ? good : inner.state(); }

    @Override
    public void reset() { inner.reset(); }

    @Override
    public Map<String, Object> debug() { return inner.debug(); }
}
