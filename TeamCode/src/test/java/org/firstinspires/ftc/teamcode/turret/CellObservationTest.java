package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.VisionConfig;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;

import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

public class CellObservationTest {
    private static final int RED_AUDIENCE = 34;

    @Before public void setUp() { TestSupport.resetConfig(); }

    @Test public void obliqueClusterCenterFromTwoOrMoreTags() {
        double angle = Math.toRadians(-60); // Row seen well off head-on.
        for (int[] members : new int[][]{{0, 3}, {1, 2}, {0, 1, 2, 3}, {2, 3}}) {
            List<TagSample> tags = TestSupport.cluster(RED_AUDIENCE, members, 70, 15, 20,
                    Math.cos(angle), Math.sin(angle));
            CellObservation.Result r = CellObservation.observe(tags, RED_AUDIENCE);
            assertNotNull(r);
            assertEquals(70, r.forward, 1e-9);
            assertEquals(15, r.left, 1e-9);
            assertEquals(members.length, r.tagCount);
        }
    }

    @Test public void pitchedCameraStillFindsCenter() {
        VisionConfig.CAMERA_PITCH_DEG = 25;
        double[] right = TestSupport.rightOf(60, -10);
        List<TagSample> tags = TestSupport.cluster(RED_AUDIENCE, new int[]{0, 1, 2, 3}, 60, -10, 30, right[0], right[1]);
        CellObservation.Result r = CellObservation.observe(tags, RED_AUDIENCE);
        assertNotNull(r);
        assertEquals(60, r.forward, 1e-9);
        assertEquals(-10, r.left, 1e-9);
        assertEquals(CellObservation.Orientation.UPRIGHT, r.orientation);
    }

    @Test public void singleTagHeadOnApproximation() {
        double[] right = TestSupport.rightOf(60, 5);
        for (int member = 0; member < 4; member++) {
            List<TagSample> tags = TestSupport.cluster(RED_AUDIENCE, new int[]{member}, 60, 5, 20, right[0], right[1]);
            CellObservation.Result r = CellObservation.observe(tags, RED_AUDIENCE);
            assertNotNull(r);
            assertEquals(60, r.forward, 1.0);
            assertEquals(5, r.left, 1.0);
            assertEquals(CellObservation.Orientation.UNKNOWN, r.orientation);
        }
    }

    @Test public void orientationFromIdOrder() {
        double[] right = TestSupport.rightOf(80, 0);
        List<TagSample> upright = TestSupport.cluster(RED_AUDIENCE, new int[]{0, 1, 3}, 80, 0, 25, right[0], right[1]);
        assertEquals(CellObservation.Orientation.UPRIGHT, CellObservation.observe(upright, RED_AUDIENCE).orientation);
        List<TagSample> inverted = TestSupport.cluster(RED_AUDIENCE, new int[]{0, 1, 3}, 80, 0, 25, -right[0], -right[1]);
        CellObservation.Result r = CellObservation.observe(inverted, RED_AUDIENCE);
        assertEquals(CellObservation.Orientation.INVERTED, r.orientation);
        assertEquals(80, r.forward, 1e-9);
        assertEquals(0, r.left, 1e-9);
        // Mid-tip: row nearly along the line of sight, so the tags overlap in the image.
        List<TagSample> edgeOn = TestSupport.cluster(RED_AUDIENCE, new int[]{1, 2}, 80, 0, 25, 1, 0);
        assertEquals(CellObservation.Orientation.UNKNOWN, CellObservation.observe(edgeOn, RED_AUDIENCE).orientation);
    }

    @Test public void ignoresOtherClustersAndBadRanges() {
        double[] right = TestSupport.rightOf(60, 0);
        List<TagSample> tags = new ArrayList<>(TestSupport.cluster(30, new int[]{0, 1}, 60, 0, 20, right[0], right[1]));
        assertNull(CellObservation.observe(tags, RED_AUDIENCE));
        tags.add(new TagSample(RED_AUDIENCE, 0, 0, 5, 0));   // Too close.
        tags.add(new TagSample(RED_AUDIENCE + 1, 0, 0, -50, 0)); // Behind the camera.
        assertNull(CellObservation.observe(tags, RED_AUDIENCE));
    }
}
