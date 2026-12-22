package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Moving balls into the flywheel: the pollen blocker servo, the intake's feed power, and when the
 * blocker may open (ShotGate). Read every loop.
 */
@Config("Transfer")
public final class TransferConfig {
    private TransferConfig() { }

    /** Intake power while the blocker is open and feeding the flywheel. TUNE. */
    public static double FEED_SPEED = 1;

    /** Pollen blocker servo positions (Axon MAX, positional), measured with the Pollen Blocker Test. */
    public static double BLOCKER_OPEN_POSITION = 0.10;
    public static double BLOCKER_CLOSED_POSITION = 0.26;

    /**
     * If true, the blocker closes again whenever the robot stops being ready (for example the
     * flywheel slowing after a shot), but only after it has been open MIN_OPEN_S.
     */
    public static boolean RECHECK_BETWEEN_SHOTS = false;
    /**
     * Qual TeleOp: holding SHOOT (RT) this long without READY opens the blocker anyway (flywheel
     * must be on), so a bad aim reading never stops the driver from shooting. Seconds.
     */
    public static double TELEOP_FORCE_OPEN_AFTER_S = 1.0;
    /** Shortest time the blocker stays open once it opens, seconds. */
    public static double MIN_OPEN_S = 0.3;
}
