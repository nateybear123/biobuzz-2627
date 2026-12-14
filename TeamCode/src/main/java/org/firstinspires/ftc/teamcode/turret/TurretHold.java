package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.TurretBenchConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

/**
 * Test-OpMode position hold that actually reaches the target: TurretConfig.KP and KS plus an
 * integral (TurretBenchConfig.HOLD_KI) that builds until friction is beaten. Power goes through
 * {@link TurretAxis#manual}, so MAX_POWER and the soft limits still apply.
 */
public final class TurretHold {
    private double integral;

    /** Forget the built-up integral; call when the target changes. */
    public void reset() { integral = 0; }

    /** One step toward {@code targetDeg}. Returns the error in degrees (NaN if it cannot move). */
    public double update(TurretAxis axis, double targetDeg, double dt) {
        if (!axis.homed() || !Double.isFinite(targetDeg)) { axis.stop(); return Double.NaN; }
        double error = Math.toRadians(targetDeg) - axis.angle();
        // Integrate only near the target so a big move does not wind it up.
        if (Math.abs(error) < Math.toRadians(10)) integral += error * dt;
        double iMax = TurretBenchConfig.HOLD_I_MAX;
        double iTerm = Math.max(-iMax, Math.min(iMax, TurretBenchConfig.HOLD_KI * integral));
        if (TurretBenchConfig.HOLD_KI > 0) integral = iTerm / TurretBenchConfig.HOLD_KI;
        boolean onTarget = Math.abs(error) <= Math.toRadians(TurretBenchConfig.ON_TARGET_DEG);
        axis.manual(TurretConfig.KP * error + iTerm + (onTarget ? 0 : Math.copySign(TurretConfig.KS, error)));
        return Math.toDegrees(error);
    }

    public static boolean onTarget(double errorDeg) {
        return Double.isFinite(errorDeg) && Math.abs(errorDeg) <= TurretBenchConfig.ON_TARGET_DEG;
    }
}
