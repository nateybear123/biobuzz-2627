package org.firstinspires.ftc.teamcode.dashboard;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import dev.frozenmilk.sinister.loading.Pinned;
import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.TelemetryBackend;

/**
 * Sends NextFTC telemetry ({@code Telemetry.log}) to Slothboard, together with whatever was drawn
 * on {@link #field()} during the same loop. NextFTC calls {@link #update()} after every
 * {@code periodic()} / {@code disabledPeriodic()}, which sends one packet per loop.
 *
 * <p>{@code @Pinned}: NextFTC keeps its backends in a static set that Sloth does not reload, so
 * this class must not be reloaded either, or each {@code deploySloth} would register another copy.
 * After changing this file, do a normal install (TeamCode run configuration), not deploySloth.
 */
@Pinned
public final class SlothboardTelemetry implements TelemetryBackend {
    private static SlothboardTelemetry instance;

    private TelemetryPacket packet = new TelemetryPacket();

    private SlothboardTelemetry() { }

    /** Register with NextFTC once per app run. Safe to call from every OpMode. */
    public static synchronized void install() {
        if (instance == null) {
            instance = new SlothboardTelemetry();
            Telemetry.addBackend(instance);
        }
    }

    /** The field overlay for this loop's packet (FTC field frame, inches). */
    public static Canvas field() {
        install();
        return instance.packet.fieldOverlay();
    }

    /** For raw numbers, so Slothboard can graph them (a formatted "1500 / 1490" string cannot be). */
    public static void put(String key, Object value) {
        install();
        instance.packet.put(key, value);
    }

    @Override
    public void addData(String key, String value) {
        packet.put(key, value);
    }

    @Override
    public void addLine(String line) {
        packet.addLine(line);
    }

    @Override
    public void update() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) dashboard.sendTelemetryPacket(packet);
        packet = new TelemetryPacket();
    }
}
