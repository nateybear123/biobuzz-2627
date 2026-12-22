package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.Test;
import static org.junit.Assert.*;

public class BrakeDetectorTest {
    private static boolean step(BrakeDetector b, double t, double v) {
        return b.update(t, v, 30, 6, 0.0, 0.3);
    }

    @Test public void onWhileSlowingThenHoldsBriefly() {
        BrakeDetector b = new BrakeDetector();
        assertFalse(step(b, 0.00, 50));
        assertFalse(step(b, 0.02, 50)); // steady
        assertFalse(step(b, 0.04, 51)); // speeding up
        assertTrue(step(b, 0.06, 49));  // -100 in/s^2
        assertTrue(step(b, 0.30, 49));  // steady again but held
        assertFalse(step(b, 0.40, 49));
    }

    @Test public void ignoresSlowCreepAndUnknownSpeed() {
        BrakeDetector b = new BrakeDetector();
        step(b, 0, 5);
        assertFalse(step(b, 0.02, 3)); // below min speed
        assertFalse(b.update(0.04, Double.NaN, 30, 6, 0, 0.3));
    }
}
