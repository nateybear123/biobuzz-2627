package org.firstinspires.ftc.teamcode.qualifiers;

import org.junit.Test;
import static org.junit.Assert.*;

public class TeleOpControlsTest {
    @Test public void stopClosesAlreadyOpenGateAndZerosIntake() {
        TeleOpControls c = new TeleOpControls();
        org.firstinspires.ftc.teamcode.turret.ShotGate gate =
                new org.firstinspires.ftc.teamcode.turret.ShotGate();
        org.firstinspires.ftc.teamcode.subsystems.Intake intake =
                new org.firstinspires.ftc.teamcode.subsystems.Intake();
        c.update(true, false, false, false, true, true);
        intake.setRunning(c.intakeOn, c.reverse);
        intake.setFeeding(gate.update(0, c.shoot, c.forceFeed, true));
        assertTrue(gate.isOpen());
        c.update(false, false, true, false, true, true);
        intake.setRunning(c.intakeOn, c.reverse);
        intake.setFeeding(gate.update(0.01, c.shoot, c.forceFeed, true));
        assertFalse(gate.isOpen());
        assertEquals(0, intake.getPower(), 0);
    }

    @Test public void reverseRestoresIntakeAndBlocksFeeding() {
        TeleOpControls c = new TeleOpControls();
        c.update(true, false, false, false, false, false);
        c.update(true, false, false, true, true, true);
        assertTrue(c.intakeOn);
        assertTrue(c.reverse);
        assertFalse(c.shoot);
        assertFalse(c.forceFeed);
        c.update(false, false, false, false, false, false);
        assertTrue(c.intakeOn);
        assertFalse(c.reverse);
        c.update(true, false, false, false, false, false);
        assertFalse(c.intakeOn);
        c.update(false, false, false, true, false, false);
        c.update(false, false, false, false, false, false);
        assertFalse(c.intakeOn);
    }

    @Test public void stopWinsAndHeldTriggersCannotRestart() {
        TeleOpControls c = new TeleOpControls();
        c.update(true, true, true, true, true, true);
        assertStopped(c);
        c.update(true, true, false, true, true, true);
        assertStopped(c);
        c.update(false, false, false, false, false, false);
        c.update(false, false, false, false, true, false);
        assertTrue(c.shoot);
        assertTrue(c.flywheelOn);
    }

    @Test public void shootLeavesFlywheelRunningAndForceAloneDoesNotSpinUp() {
        TeleOpControls c = new TeleOpControls();
        c.update(false, false, false, false, false, true);
        assertTrue(c.forceFeed);
        assertFalse(c.flywheelOn);
        c.update(false, false, false, false, true, false);
        c.update(false, false, false, false, false, false);
        assertFalse(c.shoot);
        assertTrue(c.flywheelOn);
    }

    private static void assertStopped(TeleOpControls c) {
        assertFalse(c.intakeOn);
        assertFalse(c.flywheelOn);
        assertFalse(c.shoot);
        assertFalse(c.forceFeed);
        assertFalse(c.reverse);
    }
}
