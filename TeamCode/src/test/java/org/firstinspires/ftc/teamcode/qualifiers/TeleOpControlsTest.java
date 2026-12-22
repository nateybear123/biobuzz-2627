package org.firstinspires.ftc.teamcode.qualifiers;

import org.junit.Test;
import static org.junit.Assert.*;

public class TeleOpControlsTest {
    @Test public void turretIgnoresAllianceButtonAndStaysManualAfterJog() {
        TeleOpControls c = new TeleOpControls();
        assertEquals(0, c.turretDirection(true, false, false));
        assertEquals(0, c.turretDirection(false, false, false));
        assertFalse(c.tracking);
        c.turretDirection(false, false, true);
        assertTrue(c.tracking);
        c.turretDirection(false, false, true); // held: no second toggle
        assertTrue(c.tracking);
        assertEquals(1, c.turretDirection(true, false, false));
        assertEquals(0, c.turretDirection(false, false, false));
        assertFalse(c.tracking);
        assertEquals(-1, c.turretDirection(false, true, false));
        assertEquals(0, c.turretDirection(true, true, false));
        c.turretDirection(false, false, true);
        assertTrue(c.tracking);
        c.turretDirection(false, false, false);
        c.turretDirection(false, false, true);
        assertFalse(c.tracking);
    }

    @Test public void optionsHeldThroughPlayDoesNotStartTracking() {
        TeleOpControls c = new TeleOpControls();
        c.turretDirection(false, false, true);
        c.turretDirection(false, false, true);
        assertFalse(c.tracking);
        c.turretDirection(false, false, false);
        c.turretDirection(false, false, true);
        assertTrue(c.tracking);
    }

    @Test public void dpadTrimsFlywheelOncePerPress() {
        TeleOpControls c = new TeleOpControls();
        assertEquals(0, c.flywheelTrim(false, false, 20), 0);
        assertEquals(20, c.flywheelTrim(true, false, 20), 0);
        assertEquals(20, c.flywheelTrim(true, false, 20), 0);
        c.flywheelTrim(false, false, 20);
        assertEquals(40, c.flywheelTrim(true, false, 20), 0);
        assertEquals(20, c.flywheelTrim(false, true, 20), 0);
        c.flywheelTrim(false, false, 20);
        c.flywheelTrim(false, true, 20);
        c.flywheelTrim(false, false, 20);
        assertEquals(-20, c.flywheelTrim(false, true, 20), 0);
    }

    // update(intakeToggle, stopIntake, reverseHeld, flywheelTrigger, shootHeld, stopShooter)
    @Test public void flywheelTriggerTogglesOncePerPullAndNeverShoots() {
        TeleOpControls c = new TeleOpControls();
        for (double lt : new double[]{0.8, 1, 0.45, 0.6, 0}) {
            c.update(false, false, false, lt, false, false);
            assertTrue(c.flywheelOn);
            assertFalse(c.shoot);
            assertFalse(c.intakeOn);
        }
        c.update(false, false, false, 1, false, false);
        assertFalse(c.flywheelOn);
    }

    @Test public void shootOnlyWhileHeldAndRbTogglesIntakeIndependently() {
        TeleOpControls c = new TeleOpControls();
        c.update(false, false, false, 0, true, false);
        assertTrue(c.shoot);
        assertFalse(c.intakeOn);
        assertFalse(c.flywheelOn);
        c.update(true, false, false, 0, true, false);
        assertTrue(c.intakeOn);
        assertTrue(c.shoot);
        c.update(false, false, false, 0, false, false);
        assertFalse(c.shoot);
        assertTrue(c.intakeOn);
        c.update(true, false, false, 0, true, false);
        assertTrue(c.shoot);
        assertFalse(c.intakeOn);
    }

    @Test public void reverseCancelsShootAndPreservesIntakeToggle() {
        TeleOpControls c = new TeleOpControls();
        c.update(true, false, false, 0, false, false);
        c.update(true, false, true, 0, true, false);
        assertTrue(c.reverse);
        assertFalse(c.shoot);
        c.update(false, false, false, 0, false, false);
        assertTrue(c.intakeOn);
        assertFalse(c.reverse);
    }

    @Test public void oneButtonStopsBothAndHeldControlsCannotRestart() {
        TeleOpControls c = new TeleOpControls();
        c.update(true, false, false, 1, true, false);
        assertTrue(c.shoot);
        for (boolean stop : new boolean[]{true, false}) {
            c.update(true, stop, true, 1, true, stop);
            assertFalse(c.intakeOn);
            assertFalse(c.flywheelOn);
            assertFalse(c.shoot);
            assertFalse(c.reverse);
        }
        c.update(false, false, false, 0, false, false);
        c.update(false, false, false, 1, false, false);
        assertTrue(c.flywheelOn);
        c.update(true, false, false, 1, false, false);
        assertTrue(c.intakeOn);
    }

    @Test public void separateStopsOnlyStopTheirOwnSide() {
        TeleOpControls c = new TeleOpControls();
        c.update(true, false, false, 1, false, false);
        assertTrue(c.intakeOn);
        assertTrue(c.flywheelOn);
        c.update(false, false, false, 0, true, true); // operator stop
        assertFalse(c.flywheelOn);
        assertFalse(c.shoot);
        assertTrue(c.intakeOn);
        c.update(false, true, false, 0, false, false); // driver stop
        assertFalse(c.intakeOn);
        c.update(false, false, false, 1, false, false);
        assertTrue(c.flywheelOn);
    }

    @Test public void stickJogDropsToManualWithDeadband() {
        assertEquals(0, TeleOpControls.stickPower(0.1, 0.15), 0);
        assertEquals(-1, TeleOpControls.stickPower(1, 0.15), 1e-9);
        assertEquals(0.5, TeleOpControls.stickPower(-0.575, 0.15), 1e-9);
        TeleOpControls c = new TeleOpControls();
        c.turretManual(0, false);
        c.turretManual(0, true);
        assertTrue(c.tracking);
        assertEquals(-0.3, c.turretManual(-0.3, false), 0);
        assertFalse(c.tracking);
    }
}
