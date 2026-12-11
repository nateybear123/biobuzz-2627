package org.firstinspires.ftc.teamcode.dashboard;

import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Numeric target-versus-actual values for Slothboard's Graph view. Keys sharing a prefix
 * ("flywheel ...", "turret ...") graph together. Call once per loop after the subsystems update.
 */
public final class PidTelemetry {
    private PidTelemetry() { }

    public static void log(QualRobot robot) {
        flywheel(robot.flywheel);
        turret(robot.turret);
        intake(robot.intake);
    }

    /** Ticks per second. */
    public static void flywheel(Flywheel flywheel) {
        double target = flywheel.getGoalVelocity(), actual = flywheel.getCurrentVelocity();
        SlothboardTelemetry.put("flywheel target", target);
        SlothboardTelemetry.put("flywheel actual", actual);
        SlothboardTelemetry.put("flywheel error", target - actual);
    }

    /** Degrees, counterclockwise positive; power -1..1. NaN while not homed or not aiming. */
    public static void turret(Turret turret) {
        SlothboardTelemetry.put("turret target (deg)", turret.targetDegrees());
        SlothboardTelemetry.put("turret actual (deg)", turret.angleDegrees());
        SlothboardTelemetry.put("turret error (deg)", turret.errorDegrees());
        SlothboardTelemetry.put("turret power", turret.motorPower());
        SlothboardTelemetry.put("distance to goal (in)", turret.distanceToGoal());
    }

    public static void intake(Intake intake) {
        SlothboardTelemetry.put("intake power", intake.getPower());
    }
}
