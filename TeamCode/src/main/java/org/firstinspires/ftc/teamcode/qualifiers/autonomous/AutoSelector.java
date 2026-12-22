package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoLocations.Pickup;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoPlan.CellMode;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoPlan.Preset;
import org.firstinspires.ftc.teamcode.qualifiers.autonomous.AutoPlan.ShootAt;

import java.util.ArrayList;
import java.util.List;

import dev.nextftc.robot.Telemetry;

/**
 * INIT menu on gamepad 1 (edge-triggered: holding a button changes a value once).
 *   D-pad up/down     choose a row
 *   D-pad left/right  change the row's value
 *   Y                 reset to the default (Flower 1, Flower 2, Garden; keeps alliance, drive-only OFF)
 * The plan is read once at PLAY and cannot change during AUTO.
 *
 * Pickup slots can never hold the same pickup twice, and an empty slot ends the list.
 */
public final class AutoSelector {
    private enum Row {
        ALLIANCE, PRESET, PRELOADS, PRELOAD_SHOOT, PICKUP1, SHOOT1, PICKUP2, SHOOT2, PICKUP3, SHOOT3,
        PARK, CELL_MODE, DELAY, DRIVE_ONLY
    }

    private final AutoPlan plan;
    private int row;
    private boolean lastUp, lastDown, lastLeft, lastRight, lastY;
    private boolean changed = true;

    public AutoSelector(AutoPlan plan) { this.plan = plan; }

    public AutoPlan plan() { return plan; }

    /** True once after any change (the OpMode re-seeds the pose when the alliance changes). */
    public boolean consumeChanged() {
        boolean c = changed;
        changed = false;
        return c;
    }

    public void handle(Gamepad g) {
        boolean up = g.dpad_up, down = g.dpad_down, left = g.dpad_left, right = g.dpad_right, y = g.y;
        int rows = Row.values().length;
        if (up && !lastUp) row = (row + rows - 1) % rows;
        if (down && !lastDown) row = (row + 1) % rows;
        if (left && !lastLeft) change(-1);
        if (right && !lastRight) change(+1);
        if (y && !lastY) {
            Alliance keep = plan.alliance;
            AutoPlan fresh = new AutoPlan();
            plan.apply(Preset.DEFAULT);
            plan.park = fresh.park;
            plan.cellMode = fresh.cellMode;
            plan.startDelayS = fresh.startDelayS;
            plan.alliance = keep; // Y never flips the alliance by surprise.
            plan.driveOnly = false;
            plan.preloadShootAt = ShootAt.AUTO;
            java.util.Arrays.fill(plan.shootAt, ShootAt.AUTO);
            changed = true;
        }
        lastUp = up; lastDown = down; lastLeft = left; lastRight = right; lastY = y;
    }

    private void change(int dir) {
        Row r = Row.values()[row];
        switch (r) {
            case ALLIANCE: plan.alliance = plan.alliance.other(); break;
            case PRESET: {
                Preset[] presets = Preset.values();
                Preset now = plan.preset();
                int i = now == null ? (dir > 0 ? -1 : 0) : now.ordinal();
                plan.apply(presets[(i + dir + presets.length) % presets.length]);
                break;
            }
            case PICKUP1: cycleSlot(0, dir); break;
            case PICKUP2: cycleSlot(1, dir); break;
            case PICKUP3: cycleSlot(2, dir); break;
            case SHOOT1: plan.shootAt[0] = plan.shootAt[0].next(dir); break;
            case SHOOT2: plan.shootAt[1] = plan.shootAt[1].next(dir); break;
            case SHOOT3: plan.shootAt[2] = plan.shootAt[2].next(dir); break;
            case PRELOADS: plan.shootPreloads = !plan.shootPreloads; break;
            case PRELOAD_SHOOT: plan.preloadShootAt = plan.preloadShootAt.next(dir); break;
            case PARK: plan.park = !plan.park; break;
            case CELL_MODE: plan.cellMode = plan.cellMode == CellMode.VISION ? CellMode.PLANNED : CellMode.VISION; break;
            case DELAY:
                plan.startDelayS = Math.max(0, Math.min(AutoPlan.MAX_START_DELAY_S, plan.startDelayS + 0.5 * dir));
                break;
            case DRIVE_ONLY: plan.driveOnly = !plan.driveOnly; break;
        }
        changed = true;
    }

    /** Cycle a slot through NONE and the pickups not used in other slots. */
    private void cycleSlot(int slot, int dir) {
        if (slot > plan.pickups.size()) return; // Fill earlier slots first.
        Pickup current = slot < plan.pickups.size() ? plan.pickups.get(slot) : null;
        List<Pickup> options = new ArrayList<>();
        options.add(null);
        for (Pickup p : Pickup.values()) {
            int used = plan.pickups.indexOf(p);
            if (used < 0 || used == slot) options.add(p);
        }
        int i = options.indexOf(current);
        Pickup next = options.get((i + dir + options.size()) % options.size());
        if (next == null) {
            while (plan.pickups.size() > slot) plan.pickups.remove(plan.pickups.size() - 1);
        } else if (slot < plan.pickups.size()) {
            plan.pickups.set(slot, next);
        } else {
            plan.pickups.add(next);
        }
    }

    /** Menu lines for INIT telemetry. */
    public void render(RoutePlanner planner) {
        Telemetry.log("== MODULAR AUTO ==", "G1 D-pad: rows/values, Y: reset");
        if (plan.driveOnly) Telemetry.log("!!! DRIVE-ONLY TEST MODE !!!", "turn off before a match");
        line(Row.ALLIANCE, "Alliance", plan.alliance.toString());
        Preset preset = plan.preset();
        line(Row.PRESET, "Preset", preset == null ? "Custom" : preset.label);
        line(Row.PRELOADS, "Shoot preloads", plan.shootPreloads ? "YES" : "no");
        line(Row.PRELOAD_SHOOT, "  preloads shoot at", plan.shootPreloads ? plan.preloadShootAt.label : "-");
        Row[] pickupRows = {Row.PICKUP1, Row.PICKUP2, Row.PICKUP3};
        Row[] shootRows = {Row.SHOOT1, Row.SHOOT2, Row.SHOOT3};
        for (int i = 0; i < AutoPlan.MAX_PICKUPS; i++) {
            boolean used = i < plan.pickups.size();
            String value = used ? plan.pickups.get(i).label : (i == plan.pickups.size() ? "none" : "-");
            line(pickupRows[i], "Pickup " + (i + 1), value);
            line(shootRows[i], "  then shoot at", used ? plan.shootAt[i].label : "-");
        }
        line(Row.PARK, "Park", plan.park ? "YES" : "no");
        line(Row.CELL_MODE, "CELL mode", plan.cellMode == CellMode.VISION ? "VISION (Limelight tips)" : "PLANNED (assumed tips)");
        line(Row.DELAY, "Start delay", String.format("%.1f s", plan.startDelayS));
        line(Row.DRIVE_ONLY, "Drive-only test", plan.driveOnly ? "ON - NO shooter/intake/ramp (testing only!)" : "off (match mode)");
        Telemetry.log("Sequence", plan.sequenceText());
        Telemetry.log("Max POLLEN", plan.maxPollen());
        Telemetry.log("Estimate (provisional)", String.format("%.1f s of 30", plan.estimateSeconds(planner)));
        for (String e : plan.errors()) Telemetry.log("ERROR", e);
        for (String w : plan.warnings(planner)) Telemetry.log("Warning", w);
    }

    private void line(Row r, String name, String value) {
        Telemetry.log((row == r.ordinal() ? ">> " : "   ") + name, value);
    }
}
