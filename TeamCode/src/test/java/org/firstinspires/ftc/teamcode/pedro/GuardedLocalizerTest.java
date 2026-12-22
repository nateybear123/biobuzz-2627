package org.firstinspires.ftc.teamcode.pedro;

import static org.junit.Assert.assertEquals;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.junit.Test;

/** Failed Pinpoint reads (all zeros) must not reach Pedro as a pose (host JVM). */
public class GuardedLocalizerTest {
    private static final double EPS = 1e-9;

    /** Stands in for PinpointLocalizer: each update() reports the next queued reading. */
    private static final class Fake implements Localizer {
        MotionState next = MotionState.ofVelocity(new Pose(0, 0, 0), Velocity.zero());
        private MotionState state = next;

        void read(double x, double y, double headingDeg, double vx) {
            next = MotionState.ofVelocity(new Pose(x, y, Math.toRadians(headingDeg)), new Velocity(vx, 0, 0));
        }
        void failedRead() { next = MotionState.ofVelocity(new Pose(0, 0, 0), Velocity.zero()); }

        @Override public void setPose(Pose pose) { state = MotionState.ofVelocity(pose, Velocity.zero()); next = state; }
        @Override public MotionState state() { return state; }
        @Override public void update() { state = next; }
        @Override public void reset() { }
    }

    private static void assertPose(double x, double y, double headingDeg, Localizer l) {
        assertEquals(x, l.pose().x(), EPS);
        assertEquals(y, l.pose().y(), EPS);
        assertEquals(headingDeg, Math.toDegrees(l.pose().heading()), 1e-6);
    }

    @Test public void failedReadMidPathKeepsTheLastGoodPoseAndVelocity() {
        Fake pinpoint = new Fake();
        GuardedLocalizer guarded = new GuardedLocalizer(pinpoint);
        guarded.setPose(new Pose(56, 24, Math.toRadians(270)));
        pinpoint.read(20, 60, 200, 40);
        guarded.update();
        assertPose(20, 60, 200, guarded);

        int before = GuardedLocalizer.rejectedReads();
        pinpoint.failedRead();
        guarded.update();
        guarded.update();
        assertPose(20, 60, 200, guarded);
        assertEquals(40, guarded.velocity().vx, EPS);
        assertEquals(before + 2, GuardedLocalizer.rejectedReads());

        pinpoint.read(18, 66, 190, 35); // Reads come back: the real pose is used again at once.
        guarded.update();
        assertPose(18, 66, 190, guarded);
    }

    @Test public void aPinpointThatStaysSilentShowsThroughAfterTheLimit() {
        Fake pinpoint = new Fake();
        GuardedLocalizer guarded = new GuardedLocalizer(pinpoint);
        guarded.setPose(new Pose(56, 9, Math.toRadians(270)));
        pinpoint.failedRead();
        for (int i = 0; i < GuardedLocalizer.MAX_MASKED; i++) guarded.update();
        assertPose(56, 9, 270, guarded);
        guarded.update(); // One more: no longer hidden, so INIT's start-pose check and warning fire.
        assertPose(0, 0, 0, guarded);
        guarded.update();
        assertPose(0, 0, 0, guarded);
    }

    @Test public void realReadingsAreNeverChanged() {
        Fake pinpoint = new Fake();
        GuardedLocalizer guarded = new GuardedLocalizer(pinpoint);
        int before = GuardedLocalizer.rejectedReads();
        guarded.update(); // At the origin before any pose is set (tuning): zeros are real.
        assertPose(0, 0, 0, guarded);
        pinpoint.read(0.4, 0, 0, 5);
        guarded.update();
        assertPose(0.4, 0, 0, guarded);
        pinpoint.read(0, 0, 0, 0); // Back on the origin, stopped.
        guarded.update();
        assertPose(0, 0, 0, guarded);
        pinpoint.read(100, 100, 90, 0); // A large real jump (pose written on the device) is accepted.
        guarded.update();
        assertPose(100, 100, 90, guarded);
        assertEquals(before, GuardedLocalizer.rejectedReads());
    }

    @Test public void setPoseClearsTheHiddenCount() {
        Fake pinpoint = new Fake();
        GuardedLocalizer guarded = new GuardedLocalizer(pinpoint);
        guarded.setPose(new Pose(56, 9, Math.toRadians(270)));
        pinpoint.failedRead();
        for (int i = 0; i < GuardedLocalizer.MAX_MASKED - 1; i++) guarded.update();
        guarded.setPose(new Pose(88, 135, Math.toRadians(90)));
        pinpoint.failedRead();
        for (int i = 0; i < GuardedLocalizer.MAX_MASKED; i++) guarded.update();
        assertPose(88, 135, 90, guarded);
    }
}
