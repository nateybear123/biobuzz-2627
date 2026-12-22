package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

/** FieldFrame, OdometryAim, AimConfig mapping and ShotTable. */
public class GeometryTest {
    private static final double EPS = 1e-9;

    @Before public void setUp() { TestSupport.resetConfig(); }

    @Test public void fieldFrameRoundTripsAllCorners() {
        double[][] points = {{-72, -72}, {-72, 72}, {72, -72}, {72, 72}, {0, 0}, {15.8, -12.75}};
        for (double[] p : points) {
            double px = FieldFrame.pedroX(p[0], p[1]), py = FieldFrame.pedroY(p[0], p[1]);
            assertTrue(px >= 0 && px <= 144 && py >= 0 && py <= 144);
            assertEquals(p[0], FieldFrame.ftcX(px, py), EPS);
            assertEquals(p[1], FieldFrame.ftcY(px, py), EPS);
        }
        assertEquals(72, FieldFrame.pedroX(0, 0), EPS);
        assertEquals(72, FieldFrame.pedroY(0, 0), EPS);
    }

    @Test public void fieldFrameHeadingMatchesTranslation() {
        // Moving along a heading in FTC must move along the converted heading in Pedro.
        double h = Math.toRadians(30);
        double x0 = 10, y0 = -20, x1 = x0 + Math.cos(h), y1 = y0 + Math.sin(h);
        double dx = FieldFrame.pedroX(x1, y1) - FieldFrame.pedroX(x0, y0);
        double dy = FieldFrame.pedroY(x1, y1) - FieldFrame.pedroY(x0, y0);
        assertEquals(OdometryAim.wrap(FieldFrame.pedroHeading(h)), Math.atan2(dy, dx), EPS);
        assertEquals(h, FieldFrame.ftcHeading(FieldFrame.pedroHeading(h) + 2 * Math.PI), EPS);
    }

    @Test public void bearingFromPose() {
        double gx = AimConfig.goalX(true, false), gy = AimConfig.goalY();
        assertEquals(0, OdometryAim.bearing(gx - 24, gy, 0, gx, gy), EPS);
        assertEquals(-Math.PI / 2, OdometryAim.bearing(gx - 24, gy, Math.PI / 2, gx, gy), EPS);
        assertEquals(Math.PI / 2, OdometryAim.bearing(gx, gy - 30, 0, gx, gy), EPS);
        assertEquals(30, OdometryAim.distance(gx, gy - 30, 0, gx, gy), EPS);
        assertTrue(Double.isNaN(OdometryAim.bearing(gx, gy, 0, gx, gy)));
    }

    @Test public void pivotOffsetRotatesWithRobot() {
        TurretConfig.PIVOT_FORWARD = 2;
        // Facing +Y, the pivot is 2 in further along +Y than the robot reference.
        assertEquals(-Math.PI / 2, OdometryAim.bearing(-24, -2, Math.PI / 2, 0, 0), EPS);
        assertEquals(22, OdometryAim.distance(0, -24, Math.PI / 2, 0, 0), EPS);
    }

    @Test public void reachableRespectsCableLimits() {
        assertTrue(Double.isNaN(OdometryAim.reachable(Math.PI, 0)));
        assertEquals(Math.toRadians(-160), OdometryAim.reachable(Math.toRadians(-160), Math.toRadians(160)), EPS);
        TurretConfig.MIN_ANGLE_DEG = 0;
        TurretConfig.MAX_ANGLE_DEG = 360;
        assertEquals(2 * Math.PI - 0.1, OdometryAim.reachable(-0.1, 6), EPS);
        TurretConfig.MIN_ANGLE_DEG = Double.NaN;
        assertTrue(Double.isNaN(OdometryAim.reachable(0, 0)));
        assertTrue(!TurretConfig.calibrated());
    }

    @Test public void absoluteZeroRejectsImpossibleRepeatAndPreservesAutoHandoff() {
        TurretConfig.MIN_ANGLE_DEG = -115;
        TurretConfig.MAX_ANGLE_DEG = 391;
        double period = Math.toRadians(360 / 2.373);
        double raw = Math.toRadians(-156) + period;
        assertTrue(Double.isNaN(TurretAxis.resolveAbsolute(raw, Math.toRadians(-156), period)));
        assertEquals(raw, TurretAxis.resolveAbsolute(raw, Double.NaN, period), EPS);
        double rear = Math.toRadians(176);
        assertEquals(rear, TurretAxis.resolveAbsolute(rear - period, rear, period), EPS);
        assertTrue(Double.isNaN(TurretAxis.resolveAbsolute(0, 3 * period, period)));
    }

    @Test public void absoluteEncoderAngle() {
        // 1:1 on the turret: the reading is the angle, across the 0/360 wrap.
        assertEquals(Math.toRadians(30), TurretAxis.angleFromAbsolute(40, 10, 1), EPS);
        assertEquals(Math.toRadians(-20), TurretAxis.angleFromAbsolute(350, 10, 1), EPS);
        assertEquals(Math.toRadians(20), TurretAxis.angleFromAbsolute(5, 345, 1), EPS);
        // Geared up 25:7 and counting backwards: 90 encoder degrees is 25.2 turret degrees.
        assertEquals(Math.toRadians(-25.2), TurretAxis.angleFromAbsolute(100, 10, -25.0 / 7), EPS);
        // Geared down 1:2: half an encoder turn either way covers a full turret turn.
        assertEquals(Math.toRadians(-300), TurretAxis.angleFromAbsolute(210, 0, 0.5), EPS);
    }

    @Test public void allianceTagsAndGoals() {
        assertEquals(1373.2142857142858, TurretConfig.TICKS_PER_TURN, 1e-9);
        assertEquals(30, AimConfig.firstTag(false));
        assertEquals(34, AimConfig.firstTag(true));
        assertEquals(-12.75, AimConfig.goalY(), EPS);
        assertEquals(15.767, AimConfig.goalX(true, false), EPS);
        assertEquals(-15.767, AimConfig.goalX(false, false), EPS);
        AimConfig.BLUE_ALLIANCE = true;
        assertEquals(42, AimConfig.firstTag(false));
        assertEquals(38, AimConfig.firstTag(true));
        assertEquals(12.75, AimConfig.goalY(), EPS);
        assertTrue(!AimConfig.startAudienceRaised());
    }

    @Test public void shotTableInterpolatesAndClamps() {
        double[][] table = {{100, 2000}, {50, 1500}};
        assertEquals(1500, ShotTable.interpolate(table, 10), EPS);
        assertEquals(1750, ShotTable.interpolate(table, 75), EPS);
        assertEquals(2000, ShotTable.interpolate(table, 500), EPS);
        assertTrue(Double.isNaN(ShotTable.interpolate(table, Double.NaN)));
        assertTrue(Double.isNaN(ShotTable.interpolate(new double[0][], 50)));
    }
}
