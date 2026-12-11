package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.TransferConfig;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

public class ShotGateTest {
    private ShotGate gate;

    @Before public void setUp() {
        TransferConfig.RECHECK_BETWEEN_SHOTS = false;
        TransferConfig.MIN_OPEN_S = 0.3;
        gate = new ShotGate();
    }

    @Test public void staysClosedUntilReady() {
        assertFalse(gate.update(0, false, false, true));  // Ready but not asked to shoot.
        assertFalse(gate.update(0.1, true, false, false)); // Asked but not ready.
        assertTrue(gate.update(0.2, true, false, true));
    }

    @Test public void staysOpenUntilReleaseEvenIfReadinessDrops() {
        gate.update(0, true, false, true);
        assertTrue(gate.update(0.05, true, false, false)); // Flywheel dipped after a ball.
        assertFalse(gate.update(0.1, false, false, false));
    }

    @Test public void recheckClosesBetweenShotsAfterMinimumOpenTime() {
        TransferConfig.RECHECK_BETWEEN_SHOTS = true;
        gate.update(0, true, false, true);
        assertTrue(gate.update(0.1, true, false, false));  // Too soon to close.
        assertFalse(gate.update(0.4, true, false, false));
        assertTrue(gate.update(0.5, true, false, true));   // Back at speed: next ball.
    }

    @Test public void forceOpensRegardless() {
        assertTrue(gate.update(0, false, true, false));
        assertFalse(gate.update(0.1, false, false, false));
    }
}
