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
    /** Longest correction hold before giving up (LOST), s. */
    public static double CORRECT_TIMEOUT_S = 1.0;
    /**
     * Intake legs end at a wall or a flower, which the robot can press against but never quite
     * reach, so Pedro keeps trying. Once the robot has been stopped (below SETTLE_SPEED_IN_S) this
     * long, within INTAKE_STALL_MAX_IN of the intake point and on the intake path, the leg is done.
     * Measured 2026-12-15: without this, South To Garden + Garden Intake ran to its 6 s timeout.
     */
    public static double INTAKE_STALL_S = 0.4, INTAKE_STALL_MAX_IN = 4.0;

    // ---------------------------------------------------------------- Time estimates (ESTIMATE, then TUNE)
    /** Average speed over a leg for planning, in/s. ESTIMATE: Pedro max forward is ~61 in/s. */
    public static double AVG_SPEED_IN_S = 40;
    /** Extra time per separately followed leg (accelerate, brake, settle), s. ESTIMATE. */
    public static double LEG_OVERHEAD_S = 0.5;
    /** Time budgeted for one volley at a shooting node (aim + spin + feed), s. ESTIMATE. */
    public static double VOLLEY_ESTIMATE_S = 2.5;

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
    public static double MISALIGN_PAUSE_S = 0.15;
    /** A volley ends after this long no matter what, s. */
    public static double VOLLEY_TIMEOUT_S = 6.0;
    /** Stop feeding while the camera sees evidence of a HIVE tip (needs the Limelight). */
    public static boolean TIP_GUARD = true;
    /** After a tip interrupts a volley, at most this many moves to the other shooting node per volley step. */
    public static int MAX_REPOSITIONS = 1;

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
    /** Wait after commanding the flower ramp UP before driving sideways, s. TUNE. */
    public static double RAMP_UP_S = 0.35;
}
