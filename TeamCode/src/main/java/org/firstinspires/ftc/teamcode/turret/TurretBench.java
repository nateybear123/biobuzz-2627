package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Turret-only bench test: the same controls as {@link TurretFlywheelBench} without the flywheel.
 * Only the "turret" motor, the optional "turretAbs" absolute encoder and the optional "turretHome"
 * switch are used.
 *
 * gamepad1: right stick X spin (NO soft limits until homed and calibrated), A hold angle at
 * TurretBenchConfig.TARGET_DEG, bumpers target -/+ step, START home, BACK set zero, B stop.
 */
@TeleOp(name = "Turret Bench (no flywheel)", group = "Turret tests")
public final class TurretBench extends TurretFlywheelBench {
    @Override protected boolean useFlywheel() { return false; }
}
