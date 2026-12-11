package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.TurretHomingConfig;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

/** Simulated turret: 25 ticks per loop at full power, switch active between two tick values. */
public class HomingRoutineTest {
    private HomingRoutine homing;

    @Before public void setUp() {
        TestSupport.resetConfig();
        homing = new HomingRoutine();
    }

    private HomingRoutine.State run(double start, double windowLow, double windowHigh, boolean stuck) {
        return run(start, windowLow, windowHigh, stuck ? 0 : 1);
    }

    /** gain: encoder ticks per unit power per loop direction; -1 simulates a reversed encoder. */
    private HomingRoutine.State run(double start, double windowLow, double windowHigh, double gain) {
        double ticks = start, now = 0;
        homing.start(now, (int) Math.round(ticks), active(ticks, windowLow, windowHigh));
        for (int i = 0; i < 2000 && homing.state() == HomingRoutine.State.SEARCHING; i++) {
            now += 0.01;
            double power = homing.update(now, (int) Math.round(ticks), active(ticks, windowLow, windowHigh));
            ticks += gain * power * 25;
        }
        return homing.state();
    }

    private static boolean active(double ticks, double low, double high) {
        return ticks >= low && ticks <= high;
    }

    @Test public void findsSwitchAheadOfSearchDirection() {
        assertEquals(HomingRoutine.State.DONE, run(0, 100, 140, false));
        assertEquals(120, homing.middleTicks(), 3.5);
    }

    @Test public void reversesWhenSwitchIsBehind() {
        assertEquals(HomingRoutine.State.DONE, run(0, -160, -120, false));
        assertEquals(-140, homing.middleTicks(), 3.5);
    }

    @Test public void startingOnTheSwitchLeavesAndComesBack() {
        assertEquals(HomingRoutine.State.DONE, run(110, 100, 140, false));
        assertEquals(120, homing.middleTicks(), 3.5);
    }

    @Test public void failsWhenSwitchMissing() {
        assertEquals(HomingRoutine.State.FAILED, run(0, 5000, 5100, false));
        assertTrue(homing.message().contains("not found"));
    }

    @Test public void failsOnStall() {
        assertEquals(HomingRoutine.State.FAILED, run(0, 100, 140, true));
        assertTrue(homing.message().contains("Stalled"));
    }

    @Test public void stopsQuicklyIfTheTurretMovesTheWrongWay() {
        assertEquals(HomingRoutine.State.FAILED, run(0, -5000, -4900, -1));
        assertTrue(homing.message().contains("opposite"));
    }

    @Test public void reHomeStaysInsideCableLimits() {
        // Switch is far behind; the high cable limit is 50 ticks ahead of the start.
        double ticks = 0, now = 0, maxSeen = 0;
        homing.start(now, 0, false, -1000, 50);
        for (int i = 0; i < 2000 && homing.state() == HomingRoutine.State.SEARCHING; i++) {
            now += 0.01;
            double power = homing.update(now, (int) Math.round(ticks), ticks >= -160 && ticks <= -120);
            ticks += power * 25;
            maxSeen = Math.max(maxSeen, ticks);
        }
        assertEquals(HomingRoutine.State.DONE, homing.state());
        assertTrue(maxSeen <= 53);
    }

    @Test public void rejectsWrongWindowWidth() {
        TurretHomingConfig.HOME_WINDOW_TICKS = 100;
        assertEquals(HomingRoutine.State.FAILED, run(0, 100, 140, false));
        TurretHomingConfig.HOME_WINDOW_TICKS = 40;
        assertEquals(HomingRoutine.State.DONE, run(0, 100, 140, false));
    }
}
