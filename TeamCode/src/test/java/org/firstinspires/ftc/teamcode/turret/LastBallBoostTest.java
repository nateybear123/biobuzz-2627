package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.junit.Test;

import static org.junit.Assert.*;

public class LastBallBoostTest {
    @Test public void boostsAfterOpenTimeAndResetsAfterGap() {
        ShooterConfig.LAST_BALL_BOOST = 10;
        ShooterConfig.LAST_BALL_BOOST_AFTER_S = 0.9;
        ShooterConfig.VOLLEY_GAP_S = 0.5;
        ShooterConfig.FIRST_BALL_OFFSET = 0;
        LastBallBoost b = new LastBallBoost();
        assertEquals(0, b.update(0, false), 0);
        assertEquals(0, b.update(0.1, true), 0);
        assertEquals(0, b.update(0.8, true), 0);   // 0.7 s open
        assertEquals(0, b.update(1.0, false), 0);  // short gap keeps the volley
        assertEquals(10, b.update(1.3, true), 0);  // 1.0 s open in total
        assertEquals(10, b.update(1.5, false), 0); // still the same volley
        assertEquals(0, b.update(2.1, false), 0);  // closed 0.6 s: volley over
        assertEquals(0, b.update(2.2, true), 0);
    }

    @Test public void firstBallOffsetUntilBoostStarts() {
        ShooterConfig.VOLLEY_GAP_S = 0.5;
        LastBallBoost b = new LastBallBoost();
        assertEquals(-60, b.update(0, false, 60, 0.25, -60), 0);   // waiting: ball 1 speed
        assertEquals(-60, b.update(0.1, true, 60, 0.25, -60), 0);
        assertEquals(60, b.update(0.4, true, 60, 0.25, -60), 0);   // 0.3 s open: balls 2-4
        assertEquals(60, b.update(1.0, false, 60, 0.25, -60), 0);  // just closed: same volley
        assertEquals(-60, b.update(1.6, false, 60, 0.25, -60), 0); // closed 0.6 s: next volley
    }
}
