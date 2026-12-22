package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.qualifiers.autonomous.paths.LeavePaths;
import org.junit.Test;

/** The backup Leave Auto path: starts on its start pose, and blue is red rotated 180 degrees (host JVM). */
public class LeavePathsTest {
    private static final double EPS = 1e-6;

    private static double headingDeg(Pose p) { return Math.toDegrees(Angle.normalize(p.heading())); }

    @Test public void redPathMatchesTheVisualizer() {
        Path p = LeavePaths.toPark(Alliance.RED);
        Pose start = LeavePaths.start(Alliance.RED);
        assertEquals(31.7537, start.x(), EPS);
        assertEquals(132.6599, start.y(), EPS);
        assertEquals(270, headingDeg(start), 1e-4);
        assertEquals(start.x(), p.get(0).x(), EPS);
        assertEquals(start.y(), p.get(0).y(), EPS);
        assertEquals(5.7858, p.endPose().x(), EPS);
        assertEquals(112.0146, p.endPose().y(), EPS);
        for (int i = 0; i <= 10; i++) assertEquals(270, headingDeg(p.get(i / 10.0)), 1e-4);
    }

    @Test public void blueIsRedRotated180() {
        Path red = LeavePaths.toPark(Alliance.RED), blue = LeavePaths.toPark(Alliance.BLUE);
        Pose start = LeavePaths.start(Alliance.BLUE);
        assertEquals(144 - 31.7537, start.x(), EPS);
        assertEquals(144 - 132.6599, start.y(), EPS);
        assertEquals(90, headingDeg(start), 1e-4);
        for (int i = 0; i <= 10; i++) {
            Pose r = red.get(i / 10.0), b = blue.get(i / 10.0);
            assertEquals(144 - r.x(), b.x(), EPS);
            assertEquals(144 - r.y(), b.y(), EPS);
            assertEquals(90, headingDeg(b), 1e-4);
        }
    }
}
