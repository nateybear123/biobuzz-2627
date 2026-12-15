package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import com.qualcomm.robotcore.util.RobotLog;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;

/**
 * Event log for the modular auto. Every event goes to the Robot Controller log (logcat tag
 * "ModularAuto"; pull it with Android Studio Logcat or the RC's log file) with the match time,
 * and the most recent ones are kept for telemetry.
 *
 * Categories: LEG (drive leg, actual vs estimated time), SKIP (action skipped and why), ABORT,
 * NAV (correction / lost), SHOT (volleys), CELL (tip detection), PARK, PLAN.
 */
public final class AutoLog {
    public static final String TAG = "ModularAuto";

    private final DoubleSupplier clock;
    private final ArrayDeque<String> recent = new ArrayDeque<>();
    private final int keep;
    private String lastSkip = "-";

    public AutoLog(DoubleSupplier clock, int keep) {
        this.clock = clock;
        this.keep = keep;
    }

    public void event(String category, String message) {
        String line = String.format("%5.1fs %-5s %s", clock.getAsDouble(), category, message);
        recent.addLast(line);
        while (recent.size() > keep) recent.removeFirst();
        if ("SKIP".equals(category) || "ABORT".equals(category)) lastSkip = line;
        try {
            RobotLog.ii(TAG, line);
        } catch (RuntimeException ignored) {
            // Logging must never stop the routine.
        }
    }

    /** Most recent first. */
    public List<String> recent() {
        List<String> out = new ArrayList<>(recent);
        java.util.Collections.reverse(out);
        return out;
    }

    /** The last SKIP/ABORT reason, for a fixed telemetry line. */
    public String lastSkip() { return lastSkip; }
}
