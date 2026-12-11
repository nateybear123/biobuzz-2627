package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.TransferConfig;

/**
 * Decides when the pollen blocker opens. It stays closed until the operator holds SHOOT and the
 * robot is ready (turret aimed and flywheel at speed). Once open it stays open until SHOOT is
 * released, so the blocker never snaps shut on a ball halfway through.
 *
 * FORCE opens it regardless, for when aiming is not calibrated yet or something reads wrong.
 */
public final class ShotGate {
    // Tuning: TransferConfig.RECHECK_BETWEEN_SHOTS and MIN_OPEN_S.

    private boolean open;
    private double openedAt = Double.NaN;

    /** Returns true if the blocker should be open this loop. */
    public boolean update(double now, boolean shootHeld, boolean forceHeld, boolean ready) {
        if (forceHeld) return setOpen(true, now);
        if (!shootHeld) return setOpen(false, now);
        if (!open) return setOpen(ready, now);
        if (TransferConfig.RECHECK_BETWEEN_SHOTS && !ready && now - openedAt >= TransferConfig.MIN_OPEN_S) return setOpen(false, now);
        return true;
    }

    private boolean setOpen(boolean value, double now) {
        if (value && !open) openedAt = now;
        open = value;
        return open;
    }

    public boolean isOpen() { return open; }
}
