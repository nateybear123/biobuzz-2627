package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.config.TurretHomingConfig;

/**
 * Finds the turret's magnetic limit switch by sweeping slowly, with no hardware dependency.
 *
 * Sweeps toward HOME_SEARCH_DIRECTION, then once the other way, up to HOME_SEARCH_RANGE_DEG from
 * where it started. Crossing the switch completely in one direction gives an entry and an exit
 * tick; their midpoint is the home reference. Starting on the switch, it first drives off it and
 * then comes back across. It fails on timeout, stall (likely a hard stop or cable limit), a window
 * of the wrong width, or not finding the switch.
 */
public final class HomingRoutine {
    public enum State { IDLE, SEARCHING, DONE, FAILED }

    /** Allows for coasting after a reversal before calling it a wrong-way move. */
    private static final double WRONG_WAY_DEG = 10;

    private State state = State.IDLE;
    private String message = "Not started";
    private int dir, startTicks, rangeTicks, legStartTicks;
    private boolean leaving, reversed, wasActive;
    private double enterTicks = Double.NaN, middleTicks = Double.NaN;
    private double startTime, stallSince;
    private int stallTicks;
    private double lowTicks = Double.NEGATIVE_INFINITY, highTicks = Double.POSITIVE_INFINITY;

    /** Re-homing an already-homed turret: never sweep outside these encoder ticks (cable limits). */
    public void start(double now, int ticks, boolean switchActive, double lowLimit, double highLimit) {
        start(now, ticks, switchActive);
        lowTicks = Double.isFinite(lowLimit) ? lowLimit : Double.NEGATIVE_INFINITY;
        highTicks = Double.isFinite(highLimit) ? highLimit : Double.POSITIVE_INFINITY;
    }

    public void start(double now, int ticks, boolean switchActive) {
        state = State.SEARCHING;
        message = "Searching for home switch";
        dir = TurretHomingConfig.HOME_SEARCH_DIRECTION >= 0 ? 1 : -1;
        startTicks = ticks;
        rangeTicks = (int) Math.round(TurretHomingConfig.HOME_SEARCH_RANGE_DEG / 360.0 * TurretConfig.TICKS_PER_TURN);
        legStartTicks = ticks;
        leaving = switchActive;
        reversed = false;
        wasActive = switchActive;
        enterTicks = Double.NaN;
        middleTicks = Double.NaN;
        startTime = now;
        stallSince = now;
        stallTicks = ticks;
        lowTicks = Double.NEGATIVE_INFINITY;
        highTicks = Double.POSITIVE_INFINITY;
    }

    /** Returns the motor power to apply this loop; 0 once finished. */
    public double update(double now, int ticks, boolean switchActive) {
        if (state != State.SEARCHING) return 0;
        if (now - startTime > TurretHomingConfig.HOME_TIMEOUT_S) return fail("Timed out");
        if (Math.abs(ticks - stallTicks) >= TurretHomingConfig.HOME_STALL_TICKS) {
            stallTicks = ticks;
            stallSince = now;
        } else if (now - stallSince > TurretHomingConfig.HOME_STALL_S) {
            return fail("Stalled: check direction, power and cable limits");
        }

        // Encoder must move the way the power pushes, or the sweep could run into the cables.
        if (dir * (ticks - legStartTicks) < -WRONG_WAY_DEG / 360.0 * TurretConfig.TICKS_PER_TURN) {
            return fail("Turret moved opposite to power: check REVERSE_MOTOR and encoder wiring");
        }
        if (Math.abs(ticks - startTicks) > rangeTicks * 1.25 + Math.max(0, TurretHomingConfig.HOME_WINDOW_TICKS)) {
            return fail("Travelled past the search range");
        }

        if (leaving) {
            if ((dir > 0 && ticks >= highTicks) || (dir < 0 && ticks <= lowTicks)) {
                return fail("Reached a cable limit while leaving the switch");
            }
            if (!switchActive) {
                leaving = false;
                dir = -dir;
                legStartTicks = ticks;
                wasActive = false;
            }
            return dir * TurretHomingConfig.HOME_POWER;
        }

        if (switchActive && !wasActive) enterTicks = ticks;
        if (!switchActive && wasActive && Double.isFinite(enterTicks)) {
            double width = Math.abs(ticks - enterTicks);
            double expected = TurretHomingConfig.HOME_WINDOW_TICKS;
            if (expected > 0 && Math.abs(width - expected) > TurretHomingConfig.HOME_WINDOW_TOLERANCE * expected) {
                return fail(String.format("Switch window %.0f ticks, expected %.0f", width, expected));
            }
            middleTicks = (enterTicks + ticks) / 2.0;
            state = State.DONE;
            message = String.format("Homed (window %.0f ticks)", width);
            return 0;
        }
        wasActive = switchActive;

        boolean atLimit = (dir > 0 && ticks >= highTicks) || (dir < 0 && ticks <= lowTicks);
        if (atLimit && switchActive) return fail("Reached a cable limit while on the switch");
        if (!switchActive && (dir * (ticks - startTicks) > rangeTicks || atLimit)) {
            if (reversed) return fail("Switch not found within search range");
            reversed = true;
            dir = -dir;
            legStartTicks = ticks;
            enterTicks = Double.NaN;
        }
        return dir * TurretHomingConfig.HOME_POWER;
    }

    private double fail(String why) {
        state = State.FAILED;
        message = "Homing failed: " + why;
        return 0;
    }

    public void cancel() {
        if (state == State.SEARCHING) fail("Cancelled");
    }

    public State state() { return state; }
    public String message() { return message; }
    /** Encoder ticks at the middle of the switch window, valid when DONE. */
    public double middleTicks() { return middleTicks; }
}
