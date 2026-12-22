package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Turret absolute encoder (ELC Encoder V2 analog output on a hub analog port, named "turretAbs").
 * It sets the turret zero when an OpMode initializes, with no motion. The motor encoder still
 * measures the angle afterwards. Values marked MEASURE come from the "Turret Bench" OpMode.
 */
@Config("Turret Absolute")
public final class TurretAbsoluteConfig {
    private TurretAbsoluteConfig() { }

    /** Voltage at the top of the encoder's range (one full encoder turn). */
    public static double MAX_VOLTS = 3.3;
    /**
     * MEASURE: encoder turns per one turret turn. Negative when the reading goes down as the
     * turret turns counterclockwise. The bench OpMode shows it as "abs turns per turret turn".
     */
    public static double ENCODER_TURNS_PER_TURRET_TURN = -2.373; // Measured on the bench.
    /** MEASURE: encoder reading, 0-360 degrees, with the barrel at robot forward (bench BACK sets it). */
    // Re-measured 2026-12-17 (was 284.509 on 12-13): the encoder had shifted ~44 turret deg. Check each event.
    public static double FORWARD_DEG = 28.473;

    public static boolean calibrated() {
        return Double.isFinite(MAX_VOLTS) && MAX_VOLTS > 0 && Double.isFinite(FORWARD_DEG)
                && Double.isFinite(ENCODER_TURNS_PER_TURRET_TURN) && ENCODER_TURNS_PER_TURRET_TURN != 0;
    }

    /**
     * The encoder repeats every this many turret degrees. When it is under 360 the turret must be
     * within half of it either side of forward when the OpMode initializes.
     */
    public static double repeatDegrees() { return 360 / Math.abs(ENCODER_TURNS_PER_TURRET_TURN); }
}
