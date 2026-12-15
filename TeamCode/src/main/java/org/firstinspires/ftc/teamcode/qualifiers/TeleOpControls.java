package org.firstinspires.ftc.teamcode.qualifiers;

/** Single-driver mechanism intent. STOP requires held feed controls to be released before rearming. */
final class TeleOpControls {
    boolean intakeOn, flywheelOn, shoot, forceFeed, reverse;
    private boolean lastToggle, lastPreSpin, stopped;

    void update(boolean toggle, boolean preSpin, boolean stop, boolean reverseHeld,
                boolean shootHeld, boolean forceHeld) {
        if (stop) {
            intakeOn = flywheelOn = false;
            stopped = true;
        } else if (stopped && !reverseHeld && !shootHeld && !forceHeld && !toggle && !preSpin) {
            stopped = false;
        }
        if (!stopped) {
            if (toggle && !lastToggle) intakeOn = !intakeOn;
            if ((preSpin && !lastPreSpin) || shootHeld) flywheelOn = true;
        }
        reverse = !stopped && reverseHeld;
        shoot = !stopped && !reverse && shootHeld;
        forceFeed = !stopped && !reverse && forceHeld;
        lastToggle = toggle;
        lastPreSpin = preSpin;
    }
}
