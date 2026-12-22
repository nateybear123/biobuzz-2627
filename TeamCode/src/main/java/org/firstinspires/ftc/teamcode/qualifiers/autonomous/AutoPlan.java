package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.ModularAutoConfig;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Node;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Pickup;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * What the drive team picked in INIT: alliance, the ordered pickups and options. The routine is
 *   start -> [shoot preloads] -> (collect pickup -> shoot at the active CELL)* -> [park]
 * The last selection is kept in {@link #current} while the app runs, so it survives between matches.
 */
public final class AutoPlan {
    public enum CellMode {
        /** Shoot at the CELL the turret's tracker reports (Limelight tip detection). Default. */
        VISION,
        /** Fallback: also ASSUME tips after ModularAutoConfig.PLANNED_TIP_* shots. Less robust. */
        PLANNED
    }

    /** Where a volley is shot from. AUTO = in front of the raised CELL (the original behavior). */
    public enum ShootAt {
        AUTO("AUTO (raised CELL)", null), SOUTH("SOUTH", Node.SOUTH), NORTH("NORTH", Node.NORTH);

        public final String label;
        /** The fixed node, or null for AUTO. */
        public final Node node;

        ShootAt(String label, Node node) { this.label = label; this.node = node; }

        public ShootAt next(int dir) {
            ShootAt[] all = values();
            return all[(ordinal() + dir + all.length) % all.length];
        }
    }

    public enum Preset {
        FLOWERS_FIRST("Full 16 (default): Flower 1, Flower 2, Garden", Pickup.FLOWER1, Pickup.FLOWER2, Pickup.GARDEN),
        FULL("Full 16: Garden, Flower 2, Flower 1", Pickup.GARDEN, Pickup.FLOWER2, Pickup.FLOWER1),
        FULL_ORIGINAL("Full 16 alt: Garden, Flower 1, Flower 2", Pickup.GARDEN, Pickup.FLOWER1, Pickup.FLOWER2),
        PARTNER_GARDEN("12, partner takes Garden: Flower 2, Flower 1", Pickup.FLOWER2, Pickup.FLOWER1),
        PARTNER_FLOWER2("12, partner takes Flower 2: Garden, Flower 1", Pickup.GARDEN, Pickup.FLOWER1),
        PARTNER_FLOWER1("12, partner takes Flower 1: Garden, Flower 2", Pickup.GARDEN, Pickup.FLOWER2),
        SAFE("Safe 8: Garden", Pickup.GARDEN),
        PRELOAD_ONLY("Emergency 4: preloads + park");

        public final String label;
        public final List<Pickup> pickups;

        /** What a fresh plan and the INIT menu's Y reset use. */
        public static final Preset DEFAULT = FLOWERS_FIRST;

        Preset(String label, Pickup... pickups) {
            this.label = label;
            this.pickups = Collections.unmodifiableList(Arrays.asList(pickups));
        }
    }

    public static final int MAX_PICKUPS = 3;
    public static final int CAPACITY = 4;
    public static final double AUTO_SECONDS = 30.0;
    public static final double MAX_START_DELAY_S = 15.0;

    /** Selection kept across OpMode runs (static, lives as long as the Robot Controller app). */
    public static AutoPlan current = new AutoPlan();

    public Alliance alliance = Alliance.RED;
    public boolean shootPreloads = true;
    public final List<Pickup> pickups = new ArrayList<>(Preset.DEFAULT.pickups);
    /** Where to shoot the preloads, and the volley after each pickup slot (same index as pickups). */
    public ShootAt preloadShootAt = ShootAt.AUTO;
    public final ShootAt[] shootAt = {ShootAt.AUTO, ShootAt.AUTO, ShootAt.AUTO};
    public boolean park = true;
    public CellMode cellMode = CellMode.VISION;
    public double startDelayS = 0;
    /** Testing: drive the whole routine but never run the flywheel, intake, blocker or flower ramp. */
    public boolean driveOnly = false;

    public AutoPlan copy() {
        AutoPlan p = new AutoPlan();
        p.alliance = alliance;
        p.shootPreloads = shootPreloads;
        p.pickups.clear();
        p.pickups.addAll(pickups);
        p.preloadShootAt = preloadShootAt;
        System.arraycopy(shootAt, 0, p.shootAt, 0, shootAt.length);
        p.park = park;
        p.cellMode = cellMode;
        p.startDelayS = startDelayS;
        p.driveOnly = driveOnly;
        return p;
    }

    public void apply(Preset preset) {
        pickups.clear();
        pickups.addAll(preset.pickups);
        shootPreloads = true;
    }

    /** The preset matching the pickup list, or null if custom. */
    public Preset preset() {
        for (Preset p : Preset.values()) if (p.pickups.equals(pickups)) return p;
        return null;
    }

    /** POLLEN the plan tries to launch (4 per pickup + preloads). */
    public int maxPollen() { return (shootPreloads ? CAPACITY : 0) + CAPACITY * pickups.size(); }

    /** Problems that make the plan unusable. Empty = OK to run. */
    public List<String> errors() {
        List<String> errors = new ArrayList<>();
        if (pickups.size() > MAX_PICKUPS) errors.add("Too many pickups");
        for (int i = 0; i < pickups.size(); i++) {
            if (pickups.get(i) == null) errors.add("Empty pickup slot " + (i + 1));
            else if (pickups.indexOf(pickups.get(i)) != i) errors.add(pickups.get(i).label + " picked twice (staged POLLEN are gone after the first pickup)");
        }
        if (!shootPreloads && !pickups.isEmpty())
            errors.add("Preloads OFF but pickups selected: the robot already holds 4 (capacity 4)");
        if (!(startDelayS >= 0 && startDelayS <= MAX_START_DELAY_S)) errors.add("Start delay out of range");
        return errors;
    }

    /** Things the drive team should know but that do not block the plan. */
    public List<String> warnings(RoutePlanner planner) {
        List<String> warnings = new ArrayList<>();
        double estimate = estimateSeconds(planner);
        double limit = AUTO_SECONDS - ModularAutoConfig.PARK_BUFFER_S;
        if (estimate > limit)
            warnings.add(String.format("Estimate %.1fs > %.0fs: later pickups will be skipped at runtime", estimate, limit));
        if (cellMode == CellMode.PLANNED) warnings.add("PLANNED CELL mode: assumes tips by shot count (less robust)");
        if (driveOnly) warnings.add("DRIVE-ONLY TEST: shooter, intake and ramp stay off");
        if (!park) warnings.add("Park OFF");
        if (startDelayS > 0) warnings.add(String.format("Waits %.1fs before moving", startDelayS));
        return warnings;
    }

    /**
     * Rough duration (s) with PROVISIONAL constants: every volley is assumed to need the farther
     * shooting node, so it is pessimistic about tips. Replace constants with measured ones.
     * Note the FULL order (Garden, Flower 2, Flower 1) is fastest when the HIVE tips as
     * expected (preloads SOUTH, then NORTH for Garden + Flower 2, then SOUTH for Flower 1); the
     * shooting node is still chosen at runtime from the detected CELL.
     */
    public double estimateSeconds(RoutePlanner planner) {
        double t = startDelayS;
        Node at = Node.START;
        if (shootPreloads || !pickups.isEmpty()) {
            t += planner.routeSeconds(at, Node.SOUTH);
            at = Node.SOUTH;
            if (shootPreloads && preloadShootAt.node != null) {
                t += planner.routeSeconds(at, preloadShootAt.node);
                at = preloadShootAt.node;
            }
            if (shootPreloads) t += ModularAutoConfig.VOLLEY_ESTIMATE_S;
        }
        for (int i = 0; i < pickups.size(); i++) {
            Pickup p = pickups.get(i);
            if (p == null) continue;
            t += planner.routeSeconds(at, p.intake) + AutoConfig.INTAKE_DWELL_S; // Ramp time is in routeSeconds.
            Node fixed = shootAt[i].node;
            double toSouth = planner.routeSeconds(p.intake, Node.SOUTH);
            double toNorth = planner.routeSeconds(p.intake, Node.NORTH);
            if (fixed != null) {
                at = fixed;
                t += planner.routeSeconds(p.intake, fixed);
            } else {
                at = toSouth >= toNorth ? Node.SOUTH : Node.NORTH;
                t += Math.max(toSouth, toNorth);
            }
            t += ModularAutoConfig.VOLLEY_ESTIMATE_S;
        }
        if (park) t += planner.parkSeconds(at);
        return t;
    }

    public String sequenceText() {
        StringBuilder sb = new StringBuilder(driveOnly ? "[DRIVE-ONLY] " : "");
        sb.append(shootPreloads ? "Shoot" + where(preloadShootAt) : "Start");
        for (int i = 0; i < pickups.size(); i++) {
            Pickup p = pickups.get(i);
            sb.append(" > ").append(p == null ? "?" : p.label).append(" > Shoot").append(where(shootAt[i]));
        }
        if (park) sb.append(" > Park");
        return sb.toString();
    }

    private static String where(ShootAt s) { return s.node == null ? "" : " " + s.node; }
}
