package org.firstinspires.ftc.teamcode.qualifiers;

/**
 * Mechanism intent for one or two drivers. The intake and the shooter each have their own STOP; after a
 * STOP, the held controls of that side must be released before they work again. With one driver both
 * STOPs are the same button.
 */
final class TeleOpControls {
    boolean intakeOn, flywheelOn, shoot, reverse;
    private boolean lastToggle, lastFlywheelPull, intakeStopped, shooterStopped;

    boolean tracking;
    private boolean lastTrackToggle, waitForRelease = true;

    /** Flywheel trim added to the distance-based speed, ticks/s. D-pad up/down step it. */
    double flywheelTrim;
    private boolean lastTrimUp, lastTrimDown;

    /** D-pad jog: left = +1, right = -1. See {@link #turretManual}. */
    int turretDirection(boolean left, boolean right, boolean trackToggle) {
        return (int) turretManual(left == right ? 0 : left ? 1 : -1, trackToggle);
    }

    /**
     * Manual turret power (+ = left); any jog drops to manual, trackToggle flips tracking on a fresh press.
     * Ignores alliance selection / START homing held through PLAY.
     */
    double turretManual(double power, boolean trackToggle) {
        boolean jog = power != 0;
        if (waitForRelease) {
            waitForRelease = jog || trackToggle;
            lastTrackToggle = trackToggle;
            return 0;
        }
        if (jog) tracking = false;
        else if (trackToggle && !lastTrackToggle) tracking = !tracking;
        lastTrackToggle = trackToggle;
        return power;
    }

    /** Stick to turret power: deadband, then rescaled so it starts from 0. Stick right turns right. */
    static double stickPower(double stickX, double deadband) {
        double m = Math.abs(stickX);
        if (m <= deadband) return 0;
        return -Math.signum(stickX) * Math.min(1, (m - deadband) / (1 - deadband));
    }

    /** One step per press; returns the trim. */
    double flywheelTrim(boolean up, boolean down, double step) {
        if (up && !lastTrimUp) flywheelTrim += step;
        if (down && !lastTrimDown) flywheelTrim -= step;
        lastTrimUp = up;
        lastTrimDown = down;
        return flywheelTrim;
    }

    /**
     * @param intakeToggle    toggles the intake (RB)
     * @param stopIntake      intake off; held intake controls must be released after
     * @param reverseHeld     reverse the intake while held (LB)
     * @param flywheelTrigger analog trigger that toggles the flywheel (LT)
     * @param shootHeld       shoot button held (RT); {@link #shoot} is the request, the ShotGate decides
     * @param stopShooter     flywheel off and blocker closed; held shooter controls must be released after
     */
    void update(boolean intakeToggle, boolean stopIntake, boolean reverseHeld,
                double flywheelTrigger, boolean shootHeld, boolean stopShooter) {
        // Require a clear release before another toggle, even if the trigger jitters near halfway.
        boolean pull = flywheelTrigger > (lastFlywheelPull ? 0.25 : 0.5);
        if (stopIntake) {
            intakeOn = false;
            intakeStopped = true;
        } else if (intakeStopped && !reverseHeld && !intakeToggle) {
            intakeStopped = false;
        }
        if (stopShooter) {
            flywheelOn = false;
            shooterStopped = true;
        } else if (shooterStopped && !pull && !shootHeld) {
            shooterStopped = false;
        }
        if (!intakeStopped && intakeToggle && !lastToggle) intakeOn = !intakeOn;
        if (!shooterStopped && pull && !lastFlywheelPull) flywheelOn = !flywheelOn;
        reverse = !intakeStopped && reverseHeld;
        shoot = !shooterStopped && !reverse && shootHeld;
        lastFlywheelPull = pull;
        lastToggle = intakeToggle;
    }
}
