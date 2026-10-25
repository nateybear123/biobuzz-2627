package org.firstinspires.ftc.teamcode.turret;

/**
 * Decides when the pollen blocker opens. It stays closed until the operator holds SHOOT and the
 * robot is ready (turret aimed and flywheel at speed). Once open it stays open until SHOOT is
 * released, so the blocker never snaps shut on a ball halfway through.
 *
 * FORCE opens it regardless, for when aiming is not calibrated yet or something reads wrong.
 */
public final class ShotGate {
    /**
     * If true, the blocker closes again whenever the robot stops being ready (for example the
     * flywheel slowing after a shot), but only after it has been open MIN_OPEN_S.
     */
    public static boolean RECHECK_BETWEEN_SHOTS = false;
    public static double MIN_OPEN_S = 0.3;

    private boolean open;
    private double openedAt = Double.NaN;

    /** Returns true if the blocker should be open this loop. */
    public boolean update(double now, boolean shootHeld, boolean forceHeld, boolean ready) {
        if (forceHeld) return setOpen(true, now);
        if (!shootHeld) return setOpen(false, now);
        if (!open) return setOpen(ready, now);
        if (RECHECK_BETWEEN_SHOTS && !ready && now - openedAt >= MIN_OPEN_S) return setOpen(false, now);
        return true;
    }

    private boolean setOpen(boolean value, double now) {
        if (value && !open) openedAt = now;
        open = value;
        return open;
    }

    public boolean isOpen() { return open; }
}
