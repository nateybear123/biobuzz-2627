package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Modular autonomous (qualifiers/autonomous/ModularAuto). Shared feed timing comes from
 * {@link AutoConfig} (FEED_TIME_S, READY_TIMEOUT_S, PATH_TIMEOUT_S, INTAKE_DWELL_S, PARK_BY_S) so
 * both autos stay tuned together.
 *
 * Values marked ESTIMATE / TUNE are not measured. Replace them with numbers from the robot: the
 * AUTO telemetry and the Robot Controller log (tag "ModularAuto") print the measured time of every
 * drive leg and every volley next to its estimate.
 */
@Config("Modular Auto")
public final class ModularAutoConfig {
    private ModularAutoConfig() { }

    // ---------------------------------------------------------------- Path chaining
    /**
     * Two consecutive legs are joined into ONE Pedro path (no stop between them) only if the
     * direction of travel turns by at most this many degrees where they meet, and the headings
     * match. With the current paths only "South To Garden + Garden Intake" and "Garden Retreat +
     * Garden To South" qualify; every other junction is a ~80-90 degree corner. TEST before raising.
     */
    public static double CHAIN_MAX_CORNER_DEG = 30;

    // ---------------------------------------------------------------- Arrival / correction
    /** A node is CONFIRMED only when the robot is within this distance (in) and heading (deg) of it. */
    public static double ARRIVE_TOL_IN = 2.5, ARRIVE_TOL_DEG = 8.0;
    /**
     * If the robot ends a leg (or starts one) this close to the node it should be at, but outside
     * ARRIVE_TOL, it holds that node's pose (a short straight correction) until confirmed. Further
     * away the robot is LOST: it stops, and no authored path is ever started from a position the
     * path was not drawn from. Keep this small: the straight correction is only known to be safe
     * because every node has open space this close around it.
     */
    public static double CORRECT_MAX_IN = 5.0;
    /**
     * A drive that has not finished after max(this, 2 x its estimate) seconds stops and is checked
     * (corrected if close). Was AutoConfig.PATH_TIMEOUT_S = 4 s: a 0.7 s hop wasted 3.3 s (2026-12-18).
     */
    public static double LEG_TIMEOUT_MIN_S = 2.5;
    /** Longest correction hold before giving up (LOST), s. */
    public static double CORRECT_TIMEOUT_S = 1.0;
    /**
     * Intake legs end at a wall or a flower, which the robot can press against but never quite
     * reach, so Pedro keeps trying. Once the robot has been stopped (below SETTLE_SPEED_IN_S) this
     * long, within INTAKE_STALL_MAX_IN of the intake point and on the intake path, the leg is done.
     * Measured 2026-12-15: without this, South To Garden + Garden Intake ran to its 6 s timeout.
     */
    public static double INTAKE_STALL_S = 0.4, INTAKE_STALL_MAX_IN = 4.0;
    /**
     * Pushing into a flower/garden can twist or shove the robot off the intake line. If it ends a
     * pickup within RETREAT_ESCAPE_MAX_IN of the intake point and RETREAT_ESCAPE_MAX_DEG of its
     * heading, the pickup still counts and the robot backs out on a straight line from where it
     * actually is to the approach point (instead of going LOST and sitting under the flower).
     */
    public static double RETREAT_ESCAPE_MAX_IN = 10.0, RETREAT_ESCAPE_MAX_DEG = 35.0;
    /**
     * Driving INTO a pickup ends this long (s) after the intake drive's own estimated time, counted
     * from when the robot reaches the start of the intake line, even if it never reached the end
     * (blocked by the flower/POLLEN). Then the INTAKE_DWELL_S wait, then it backs out. Replaces the
     * old 4 s PATH_TIMEOUT for intake drives. It also ends earlier once the robot has stopped
     * INTAKE_STALL_S anywhere on the intake line.
     */
    public static double INTAKE_EXTRA_S = 1.0;
    /**
     * Not enough time to collect AND shoot a pickup, but enough to collect it and still park: collect
     * it anyway and park holding it, so the robot starts TeleOp loaded. false = skip it.
     */
    public static boolean COLLECT_FOR_TELEOP = true;

    // ---------------------------------------------------------------- Time estimates (ESTIMATE, then TUNE)
    /** Average speed over a leg for planning, in/s. ESTIMATE: Pedro max forward is ~61 in/s. */
    public static double AVG_SPEED_IN_S = 40;
    /** Extra time per separately followed leg (accelerate, brake, settle), s. ESTIMATE. */
    public static double LEG_OVERHEAD_S = 0.5;
    /** Time budgeted for one volley at a shooting node (aim + spin + feed), s. ESTIMATE. */
    public static double VOLLEY_ESTIMATE_S = 2.0; // Measured 2026-12-18: 1.6-1.8 s at NORTH, 3.0 s preloads.
    /**
     * A volley is started if at least this much shooting time (s) fits before park. If time runs
     * out mid-volley, the park deadline stops it and parks: part of a volley beats none.
     */
    public static double MIN_VOLLEY_S = 1.0;

    // ---------------------------------------------------------------- Parking deadline
    /**
     * Safety buffer, s. Parking starts as soon as
     *   time left <= (finish current leg) + (estimated drive to PARK from there) + PARK_BUFFER_S,
     * and every optional step is skipped unless it still leaves that much. HARD_PARK_BY_S is only a
     * last-resort backstop.
     */
    public static double PARK_BUFFER_S = 1.5;
    /**
     * Last-resort backstop for the modular auto only (AutoConfig.PARK_BY_S stays with the old auto):
     * at this match time park starts no matter what the estimates say. 0 = off.
     */
    public static double HARD_PARK_BY_S = 28.0;

    // ---------------------------------------------------------------- Shooting
    /** Robot must be slower than this (in/s and deg/s) before feeding. */
    public static double SETTLE_SPEED_IN_S = 3.0, SETTLE_TURN_DEG_S = 15.0;
    /**
     * Feeding requires the robot's ACTUAL pose this close (in / deg) to the shooting node in front
     * of the active CELL. Off by more, feeding pauses.
     */
    public static double SHOOT_POS_TOL_IN = 3.0, SHOOT_HEADING_TOL_DEG = 10.0;
    /**
     * Longest wait for every ready condition (on node, settled, turret aligned, flywheel at speed).
     * On timeout the volley is ABANDONED and the POLLEN stay in the robot; it never fires unaimed.
     */
    public static double READY_TIMEOUT_S = 3.0;
    /** Once feeding, misaligned/off-node for longer than this pauses feeding (ignores brief jitter), s. */
    public static double MISALIGN_PAUSE_S = 0.3; // Was 0.15: a shot's kick paused far-CELL volleys after ball 1.
    /** A volley ends after this long no matter what, s. */
    public static double VOLLEY_TIMEOUT_S = 6.0;
    /**
     * Let the camera switch the target CELL during Modular Auto, but never before the robot's first
     * volley has launched POLLEN (INIT and the whole first volley use the start CELL from AimConfig).
     * Why the lock: the camera read the RAISED audience CELL as tipped 1.7 s into AUTO, before any
     * shot (2026-12-20); the robot skipped the preload volley at SOUTH, drove to NORTH and hit the
     * alliance partner. After the first volley the camera can still misread and switch wrongly.
     * false = the camera never switches: the CELL only changes by ASSUME_TIP_AFTER_VOLLEY (or the
     * PLANNED counts), and TIP_GUARD never pauses.
     */
    public static boolean CAMERA_SWITCHES_CELL = true;
    /** Stop feeding while the camera sees evidence of a HIVE tip (needs the Limelight). */
    public static boolean TIP_GUARD = true;
    /** After a tip interrupts a volley, at most this many moves to the other shooting node per volley step. */
    public static int MAX_REPOSITIONS = 1;
    /**
     * After a volley the robot drives on at once; the turret keeps the camera on the CELL and a tip
     * seen on the way switches the target. After the next pickup it decides: if no tip was seen and
     * the CELL was not seen still RAISED at least TIP_SETTLE_S after the volley (the HIVE needs a
     * moment to tip), it assumes the HIVE tipped (scoring into the raised CELL tips it) and aims at
     * the other CELL. If that is wrong, the camera switches back when it sees the HIVE.
     */
    public static boolean ASSUME_TIP_AFTER_VOLLEY = true;
    public static double TIP_SETTLE_S = 1.0;
    /**
     * Let a "CELL still RAISED" camera reading after a volley cancel the assumed tip. Off: the robot
     * read the tipped (lowered) audience CELL as RAISED 2.8 s after the preload volley (2026-12-18)
     * and shot Flower 1 into the down CELL. Off = always assume a tip unless the camera saw it.
     */
    public static boolean TRUST_RAISED_READING = false;

    /**
     * PLANNED CELL mode only (fallback when the camera cannot detect tips): the HIVE is ASSUMED to
     * tip after this many total POLLEN have been fed (cumulative). Less robust than VISION mode:
     * a miss or a partner's shots break the assumption. TEST on a real HIVE before using.
     */
    public static int PLANNED_TIP_1 = 4, PLANNED_TIP_2 = 12, PLANNED_TIP_3 = 20;

    public static int plannedTip(int index) {
        return index == 0 ? PLANNED_TIP_1 : index == 1 ? PLANNED_TIP_2 : index == 2 ? PLANNED_TIP_3 : Integer.MAX_VALUE;
    }

    // ---------------------------------------------------------------- Intake / ramp
    /** Wait after commanding the flower ramp DOWN before driving into the flower, s. TUNE. */
    public static double RAMP_DOWN_S = 0.35;
    /**
     * Lower the flower ramp at the start of the drive that ends at a flower's approach point, so it
     * is already down on arrival and RAMP_DOWN_S is (usually) not waited at all. The robot still
     * stops at the approach point to line up. False: lower it only after arriving (old behavior).
     */
    public static boolean RAMP_DOWN_WHILE_DRIVING = true;
    /**
     * Top speed while driving INTO Flower 1 to collect, in/s (Pedro maxVelocityConstraint on that
     * leg only), so the robot does not ram it. Full speed is ~61 in/s. Read when each drive starts.
     */
    public static double FLOWER_INTAKE_SPEED_IN_S = 14; // Was 13: Flower 1 did not collect (2026-12-20).
    /** Same, for Flower 2, in/s. */
    public static double FLOWER2_INTAKE_SPEED_IN_S = 15; // Was 14: Flower 2 did not collect (2026-12-20).
    /** Same, for the drive into the GARDEN to collect, in/s. ~61 = no limit. */
    public static double GARDEN_INTAKE_SPEED_IN_S = 20;
    /**
     * Drives that END at a flower's approach point brake this gently: fraction of the robot's full
     * braking (Pedro maxDecelerationScale on that leg only). Lower = starts slowing earlier and
     * arrives softer; 1 = normal. Read when each drive starts.
     */
    public static double FLOWER_APPROACH_BRAKING = 0.5;
    /** Only drives at least this long (in) get FLOWER_APPROACH_BRAKING; short hops brake normally. */
    public static double FLOWER_APPROACH_BRAKING_MIN_IN = 24;

    // ---------------------------------------------------------------- Flywheel (AUTO only)
    /**
     * AUTO's own shot speed: ticks/s = AUTO_SLOPE * inches + AUTO_INTERCEPT, clamped to
     * ShooterConfig.REGRESSION_MIN/MAX_DISTANCE. Starts as a copy of the TeleOp fit (ShooterConfig
     * REGRESSION_SLOPE / REGRESSION_INTERCEPT, 2026-12-17); tune these without touching TeleOp.
     */
    public static double AUTO_SLOPE = 7.391915, AUTO_INTERCEPT = 1206.001040;
    /** AUTO's own later-ball boost (copy of ShooterConfig LAST_BALL_BOOST / _AFTER_S). */
    public static double AUTO_LAST_BALL_BOOST = 60, AUTO_LAST_BALL_BOOST_AFTER_S = 0.2;
    /**
     * AUTO: added to the speed for the FIRST ball of each volley (until the boost starts), ticks/s.
     * Negative = ball 1 slower. Tuned on the robot 2026-12-17. TUNE:
     * still long -> more negative; now short -> closer to 0.
     */
    public static double AUTO_FIRST_BALL_OFFSET = -30;
    /**
     * Added to the shot speed (ShooterConfig regression + boost) for every AUTO shot, ticks/s.
     * Negative = slower. TeleOp is not affected.
     */
    public static double AUTO_FLYWHEEL_OFFSET = 150;
    /** Extra offset while the robot's last confirmed node is SOUTH / NORTH, ticks/s. */
    public static double SOUTH_FLYWHEEL_OFFSET = 0, NORTH_FLYWHEEL_OFFSET = 0;
    /**
     * Extra offset while the turret is aiming at the FAR CELL (the one away from the audience),
     * ticks/s, from any shooting spot. Negative = lower. 2026-12-17: far-CELL shots went high (tuned to -75 on the robot) while
     * audience-CELL shots were good, so only the far CELL is lowered. TUNE: still high -> more
     * negative; now short -> closer to 0.
     */
    public static double FAR_CELL_FLYWHEEL_OFFSET = -110;
    /**
     * The ramp is raised only once the robot's MEASURED position is at least this far (in) from the
     * flower's intake point, i.e. after it has backed out from under the flower. It rises while the
     * robot keeps driving (no stop, no wait). Flower intake legs are 12-15 in long.
     * If the robot never gets clear (stuck or lost) the ramp stays down rather than lifting into the flower.
     */
    public static double RAMP_UP_CLEARANCE_IN = 8;
}
