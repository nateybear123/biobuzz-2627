package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

/**
 * ESTIMATED POLLEN in the robot. There are no ball sensors, so this is bookkeeping, not
 * measurement. It is deliberately biased toward "still holding" so it never allows a pickup that
 * could put a 5th POLLEN in the robot.
 *
 * Rules:
 *  - Start: 4 (every robot starts with exactly 4 preloads).
 *  - A pickup is ALLOWED only when the estimate is 0. After a pickup the estimate is 4. The
 *    estimate can never go above {@link #CAPACITY} or below 0.
 *  - A volley that kept the blocker open for the full feed time of every held ball counts them
 *    all as launched. A shorter (interrupted) volley counts only WHOLE per-ball intervals,
 *    rounded DOWN, so a partial feed leaves the estimate high (the next pickup is skipped).
 *
 * LIMITATIONS of time-based counting (why sensors are still worth adding):
 *  - "Blocker open long enough" is not "ball left". A jam, a ball stuck under the blocker, or a
 *    slow feed still counts as launched after the full feed time. The robot could then pick up
 *    4 more while still holding one: more than 4. Mitigation: make AutoConfig.FEED_TIME_S
 *    generously long (measured worst case for 4 balls), and watch the intake on test runs.
 *  - A pickup is assumed to collect exactly 4. Fewer collected means volleys finish early and
 *    the estimate is right again at 0 after the next volley; it never over-counts capacity.
 *  - Launched is not scored. Misses still count toward PLANNED-mode tip thresholds.
 */
public final class PollenEstimate {
    public static final int CAPACITY = 4;

    private int held = CAPACITY;
    private int launched;

    public int held() { return held; }
    public int launched() { return launched; }
    public boolean empty() { return held == 0; }

    /** A new pickup can only be attempted when the robot is (estimated) empty. */
    public boolean pickupAllowed() { return held == 0; }

    /** The robot drove through a pickup. Refused (returns false) if it was not empty. */
    public boolean onPickup() {
        if (!pickupAllowed()) return false;
        held = CAPACITY;
        return true;
    }

    /** Seconds the blocker must stay open to launch everything held. */
    public double feedSecondsNeeded(double feedTimeForFour) {
        return feedTimeForFour * held / CAPACITY;
    }

    /**
     * A volley ended after the blocker was open {@code openSeconds}. Returns how many were counted
     * as launched.
     */
    public int onFeed(double openSeconds, double feedTimeForFour) {
        if (!(openSeconds > 0) || held == 0) return 0;
        double perBall = Math.max(1e-3, feedTimeForFour / CAPACITY);
        int fired = openSeconds >= feedSecondsNeeded(feedTimeForFour) - 1e-6 ? held
                : (int) Math.floor(openSeconds / perBall + 1e-9);
        fired = Math.max(0, Math.min(held, fired));
        held -= fired;
        launched += fired;
        return fired;
    }

    /** Drive-only testing: pretend every held ball was launched. */
    public int simulateFeedAll() {
        int fired = held;
        launched += fired;
        held = 0;
        return fired;
    }
}
