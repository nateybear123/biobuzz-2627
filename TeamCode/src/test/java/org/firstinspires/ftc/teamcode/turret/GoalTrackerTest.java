package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.VisionConfig;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Simulates a robot whose odometry is off by (errX, errY) and checks that camera frames recover
 * that error, reject bad frames, and switch CELLs when the HIVE tips.
 */
public class GoalTrackerTest {
    private static final double DT = 0.02;
    private GoalTracker tracker;
    private double now;

    @Before public void setUp() {
        TestSupport.resetConfig();
        tracker = new GoalTracker();
        tracker.reset(true); // Red audience CELL raised.
        now = 100;
    }

    /** Tags of a cluster as a robot truly at (trueX, trueY) with the given heading/turret sees them. */
    private static List<TagSample> view(int firstId, double tagX, double tagY, double trueX, double trueY,
                                        double heading, double turret, boolean upright) {
        double angle = heading + turret;
        double dx = tagX - trueX, dy = tagY - trueY;
        double f = dx * Math.cos(angle) + dy * Math.sin(angle);
        double l = -dx * Math.sin(angle) + dy * Math.cos(angle);
        double[] right = TestSupport.rightOf(f, l);
        double sign = upright ? 1 : -1;
        return TestSupport.cluster(firstId, new int[]{0, 1, 2, 3}, f, l, 30, sign * right[0], sign * right[1]);
    }

    /** One loop: odometry pose (odoX, odoY), frame captured now. */
    private void step(double odoX, double odoY, double heading, double turret, List<TagSample> tags) {
        now += DT;
        tracker.record(now, odoX, odoY, heading, turret);
        tracker.update(now, tags == null ? null : new GoalTracker.Frame(now, tags));
    }

    private List<TagSample> selectedView(double trueX, double trueY, double heading, double turret) {
        return view(34, AimConfig.goalX(true, true), AimConfig.goalY(), trueX, trueY, heading, turret, true);
    }

    @Test public void convergesToOdometryError() {
        double odoX = -40, odoY = -50, errX = 3, errY = -2, heading = 0.3;
        double turret = OdometryAim.bearing(odoX, odoY, heading, AimConfig.goalX(true, false), AimConfig.goalY());
        for (int i = 0; i < 60; i++) step(odoX, odoY, heading, turret, selectedView(odoX + errX, odoY + errY, heading, turret));
        assertEquals(errX, tracker.correctionX(), 0.01);
        assertEquals(errY, tracker.correctionY(), 0.01);
        assertTrue(tracker.locked(now));
        // The corrected aim is what a perfect odometry would give from the true pose.
        double truth = OdometryAim.bearing(odoX + errX, odoY + errY, heading, AimConfig.goalX(true, false), AimConfig.goalY());
        assertEquals(truth, tracker.bearing(odoX, odoY, heading), 1e-3);
    }

    @Test public void largeJumpNeedsConfirmation() {
        double odoX = -40, odoY = -50;
        List<TagSample> far = selectedView(odoX + 20, odoY, 0, 0.5);
        step(odoX, odoY, 0, 0.5, far);
        step(odoX, odoY, 0, 0.5, far);
        assertEquals(0, tracker.correctionX(), 1e-9);
        step(odoX, odoY, 0, 0.5, far);
        assertEquals(VisionConfig.MAX_CORRECTION, Math.hypot(tracker.correctionX(), tracker.correctionY()), 1e-6);
    }

    @Test public void correctionDecaysWithoutVision() {
        for (int i = 0; i < 60; i++) step(-40, -50, 0, 0.4, selectedView(-36, -50, 0, 0.4));
        double before = tracker.correctionX();
        for (int i = 0; i < (int) ((VisionConfig.LOCK_TIMEOUT_S + VisionConfig.CORRECTION_HALF_LIFE_S) / DT); i++) {
            step(-40, -50, 0, 0.4, null);
        }
        assertFalse(tracker.locked(now));
        assertEquals(before / 2, tracker.correctionX(), before * 0.1);
    }

    @Test public void latencyUsesPoseAtCaptureTime() {
        // Robot spinning slowly; the frame was captured 0.1 s ago and odometry is perfect.
        double heading = 0;
        List<double[]> poses = new ArrayList<>();
        for (int i = 0; i < 30; i++) {
            heading += Math.toRadians(1); // 50 deg/s, under the fusion rate gate.
            now += DT;
            tracker.record(now, -40, -50, heading, 0.2);
            poses.add(new double[]{now, heading});
            if (i >= 5) {
                double[] old = poses.get(i - 5);
                tracker.update(now, new GoalTracker.Frame(old[0], selectedView(-40, -50, old[1], 0.2)));
            }
        }
        assertEquals(0, Math.hypot(tracker.correctionX(), tracker.correctionY()), 1e-6);
    }

    @Test public void fastSpinIsNotFused() {
        step(-40, -50, 0, 0, null);
        step(-40, -50, 0, Math.toRadians(5), selectedView(-37, -50, 0, Math.toRadians(5))); // 250 deg/s turret.
        assertEquals(0, tracker.correctionX(), 1e-9);
        assertTrue(tracker.lastFrameNote().contains("fast"));
    }

    @Test public void switchesWhenSelectedCellReadsLowered() {
        double turret = 0.4;
        int frames = (int) (VisionConfig.SWITCH_CONFIRM_S / DT) + 2;
        List<TagSample> lowered = view(34, AimConfig.goalX(true, true), AimConfig.goalY(), -40, -50, 0, turret, false);
        for (int i = 0; i < frames; i++) step(-40, -50, 0, turret, lowered);
        assertFalse(tracker.audienceSelected());
        assertEquals(1, tracker.autoSwitches());
        assertEquals(0, tracker.correctionX(), 1e-9);
    }

    @Test public void cameraSwitchingOffIgnoresTipEvidence() {
        tracker.setCameraSwitching(false);
        double turret = OdometryAim.bearing(-40, -50, 0, AimConfig.goalX(true, false), AimConfig.goalY());
        List<TagSample> lowered = view(34, AimConfig.goalX(true, true), AimConfig.goalY(), -40, -50, 0, turret, false);
        for (int i = 0; i < 100; i++) step(-40, -50, 0, turret, lowered);
        assertTrue(tracker.audienceSelected());
        assertEquals(0, tracker.autoSwitches());
        assertFalse(tracker.tipSuspected(now));
        tracker.setCameraSwitching(true); // Back on (next OpMode): the same evidence switches again.
        for (int i = 0; i < 100; i++) step(-40, -50, 0, turret, lowered);
        assertFalse(tracker.audienceSelected());
    }

    @Test public void switchesWhenOtherCellRaises() {
        int frames = (int) (VisionConfig.SWITCH_CONFIRM_S / DT) + 2;
        double turret = OdometryAim.bearing(0, -50, Math.PI, AimConfig.goalX(false, true), AimConfig.goalY());
        List<TagSample> otherUp = view(30, AimConfig.goalX(false, true), AimConfig.goalY(), 0, -50, Math.PI, turret, true);
        for (int i = 0; i < frames; i++) step(0, -50, Math.PI, turret, otherUp);
        assertFalse(tracker.audienceSelected());
    }

    @Test public void unfusedFramesStillDetectTipsButNeverMoveTheAim() {
        List<TagSample> offset = selectedView(-35, -50, 0, 0.4);
        for (int i = 0; i < 30; i++) {
            now += DT;
            tracker.record(now, -40, -50, 0, 0.4);
            tracker.update(now, new GoalTracker.Frame(now, offset), false);
        }
        assertEquals(0, tracker.correctionX(), 1e-9);
        assertFalse(tracker.locked(now));
        assertTrue(Double.isFinite(tracker.observedX())); // Calibration telemetry still works.

        List<TagSample> lowered = view(34, AimConfig.goalX(true, true), AimConfig.goalY(), -40, -50, 0, 0.4, false);
        for (int i = 0; i < (int) (VisionConfig.SWITCH_CONFIRM_S / DT) + 2; i++) {
            now += DT;
            tracker.record(now, -40, -50, 0, 0.4);
            tracker.update(now, new GoalTracker.Frame(now, lowered), false);
        }
        assertFalse(tracker.audienceSelected());
    }

    @Test public void oldEvidenceDoesNotSwitchOnTheNextFrame() {
        List<TagSample> lowered = view(34, AimConfig.goalX(true, true), AimConfig.goalY(), -40, -50, 0, 0.4, false);
        step(-40, -50, 0, 0.4, lowered);               // One misread frame...
        for (int i = 0; i < 500; i++) step(-40, -50, 0, 0.4, null); // ...then 10 s with no tags.
        step(-40, -50, 0, 0.4, lowered);
        assertTrue(tracker.audienceSelected());
    }

    @Test public void singleTagIsFusedOnlyRightAfterSeeingTheCellRaised() {
        double turret = 0.4;
        List<TagSample> one = new ArrayList<>(selectedView(-37, -50, 0, turret).subList(3, 4));
        for (int i = 0; i < 10; i++) step(-40, -50, 0, turret, one);
        assertEquals(0, tracker.correctionX(), 1e-9);  // Never confirmed raised: ignored.
        step(-40, -50, 0, turret, selectedView(-37, -50, 0, turret));
        double afterFull = tracker.correctionX();
        step(-40, -50, 0, turret, one);
        assertTrue(tracker.correctionX() > afterFull); // Now trusted, at reduced gain.
    }

    @Test public void poseResetDropsCorrection() {
        for (int i = 0; i < 30; i++) step(-40, -50, 0, 0.4, selectedView(-36, -50, 0, 0.4));
        assertTrue(tracker.correctionX() > 1);
        tracker.poseReset();
        assertEquals(0, tracker.correctionX(), 1e-9);
    }

    @Test public void manualSelectionBlocksAutoSwitch() {
        tracker.select(true, now);
        List<TagSample> lowered = view(34, AimConfig.goalX(true, true), AimConfig.goalY(), -40, -50, 0, 0.4, false);
        for (int i = 0; i < (int) (1.5 / DT); i++) step(-40, -50, 0, 0.4, lowered);
        assertTrue(tracker.audienceSelected());
    }

    @Test public void briefEvidenceDoesNotSwitch() {
        List<TagSample> lowered = view(34, AimConfig.goalX(true, true), AimConfig.goalY(), -40, -50, 0, 0.4, false);
        List<TagSample> raised = selectedView(-40, -50, 0, 0.4);
        for (int i = 0; i < 40; i++) step(-40, -50, 0, 0.4, i % 10 < 5 ? lowered : raised);
        assertTrue(tracker.audienceSelected());
    }
}
