package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** The two flower servos share one sweep but each has its own end points (host JVM). */
public class FlowerIntakePulleyTest {
    private static final double EPS = 1e-9;
    private double up1, down1, up2, down2;

    @Before public void setUp() {
        up1 = IntakeConfig.FLOWER_UP_POSITION; down1 = IntakeConfig.FLOWER_DOWN_POSITION;
        up2 = IntakeConfig.FLOWER_2_UP_POSITION; down2 = IntakeConfig.FLOWER_2_DOWN_POSITION;
        IntakeConfig.FLOWER_UP_POSITION = 0.30; IntakeConfig.FLOWER_DOWN_POSITION = 0.60;
        IntakeConfig.FLOWER_2_UP_POSITION = 0.70; IntakeConfig.FLOWER_2_DOWN_POSITION = 0.20; // Mirrored, longer travel.
    }

    @After public void tearDown() {
        IntakeConfig.FLOWER_UP_POSITION = up1; IntakeConfig.FLOWER_DOWN_POSITION = down1;
        IntakeConfig.FLOWER_2_UP_POSITION = up2; IntakeConfig.FLOWER_2_DOWN_POSITION = down2;
    }

    @Test public void eachServoEndsOnItsOwnPositions() {
        assertEquals(0.30, FlowerIntakePulley.position1(0), EPS);
        assertEquals(0.60, FlowerIntakePulley.position1(1), EPS);
        assertEquals(0.70, FlowerIntakePulley.position2(0), EPS);
        assertEquals(0.20, FlowerIntakePulley.position2(1), EPS);
    }

    @Test public void bothAreTheSameShareOfTheWayAtEveryMoment() {
        assertEquals(0.45, FlowerIntakePulley.position1(0.5), EPS);
        assertEquals(0.45, FlowerIntakePulley.position2(0.5), EPS);
        assertEquals(0.375, FlowerIntakePulley.position1(0.25), EPS);
        assertEquals(0.575, FlowerIntakePulley.position2(0.25), EPS);
    }

    @Test public void sweepTakesTheConfiguredTimeAndStopsAtTheEnd() {
        double f = 0;
        for (int i = 0; i < 10; i++) f = FlowerIntakePulley.approach(f, 1, 0.03, 0.6); // 0.3 s of a 0.6 s sweep.
        assertEquals(0.5, f, 1e-6);
        for (int i = 0; i < 30; i++) f = FlowerIntakePulley.approach(f, 1, 0.03, 0.6);
        assertEquals(1.0, f, EPS);
        f = FlowerIntakePulley.approach(f, 0, 0.15, 0.6); // And back up at the same rate.
        assertEquals(0.75, f, 1e-6);
    }

    @Test public void noSweepTimeJumpsStraightThere() {
        assertEquals(1.0, FlowerIntakePulley.approach(0, 1, 0.02, 0), EPS);
        assertEquals(0.0, FlowerIntakePulley.approach(1, 0, 0.02, Double.NaN), EPS);
        assertEquals(0.4, FlowerIntakePulley.approach(0.4, 1, -1, 0.6), EPS); // A clock glitch never moves it backwards.
    }
}
