package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Autonomous timing (QualAuto). Read while the routine runs, so Slothboard edits apply to the next step. */
@Config("Auto")
public final class AutoConfig {
    private AutoConfig() { }

    /** How long the blocker stays open feeding once a volley starts, seconds. TUNE: long enough for every ball. */
    public static double FEED_TIME_S = 1.5;
    /**
     * Longest wait for the turret to aim and the flywheel to reach speed before a volley. After it
     * the blocker opens as soon as the flywheel is at speed, even if the aim is not settled. Seconds.
     */
    public static double READY_TIMEOUT_S = 2.0;
    /** Extra wait after READY_TIMEOUT_S for the flywheel; then the blocker opens no matter what. Seconds. */
    public static double FLYWHEEL_TIMEOUT_S = 1.5;
    /** Give up on a path after this long and move on (robot blocked), seconds. */
    public static double PATH_TIMEOUT_S = 4.0;
    /** Wait at the end of each intake path so the last balls get pulled in, seconds. */
    public static double INTAKE_DWELL_S = 0.5;
    /** At this match time the routine stops whatever it is doing and drives to park, seconds. 0 = off. */
    public static double PARK_BY_S = 26.0;
}
