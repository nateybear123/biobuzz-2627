package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Turret-only test. Only the turret motor is powered; push the chassis by hand.
 *
 * INIT: gamepad2 D-pad left RED / right BLUE, START = home now, left stick button = turret is
 * pointing forward (no switch, or homing failed).
 * Running: Y switch CELL, START re-home, right stick manual, hold B to stop.
 * Calibration: park at a known pose and compare "Seen tag row (FTC)" with the configured value.
 */
public abstract class TurretAimTest extends OpMode {
    protected abstract boolean useCamera();

    private Turret turret;
    private Localizer localizer;
    private String localizerError;
    private boolean lastSelect, lastY, lastStart, seeded;

    @Override public void init() {
        turret = new Turret();
        turret.initialize(hardwareMap);
        turret.setMode(useCamera() ? Turret.Mode.ODOMETRY_AND_CAMERA : Turret.Mode.ODOMETRY, true);
        try {
            localizer = Constants.localizer(hardwareMap); // Keep the robot still: IMU calibration.
        } catch (RuntimeException e) {
            localizerError = e.getMessage();
        }
        seed();
    }

    private void seed() {
        seeded = localizer != null && AimConfig.startPoseSet();
        if (!seeded) return;
        double x = AimConfig.startX(), y = AimConfig.startY();
        localizer.setPose(new Pose(FieldFrame.pedroX(x, y), FieldFrame.pedroY(x, y),
                FieldFrame.pedroHeading(AimConfig.startHeading())));
    }

    @Override public void init_loop() {
        boolean select = gamepad2.dpad_left || gamepad2.dpad_right;
        if (select && !lastSelect) {
            AimConfig.BLUE_ALLIANCE = gamepad2.dpad_right;
            turret.resetTarget();
            seed();
        }
        lastSelect = select;
        if (gamepad2.start && !lastStart) turret.startHoming();
        lastStart = gamepad2.start;
        turret.initLoop(gamepad2.b);
        if (gamepad2.left_stick_button) turret.confirmForwardZero();
        if (localizer != null) localizer.update();
        telemetry.addData("Turret", turret.status());
        telemetry.addData("Alliance", AimConfig.BLUE_ALLIANCE ? "BLUE" : "RED");
        telemetry.addData("Calibrated / homed / switch", "%s / %s / %s",
                TurretConfig.calibrated(), turret.homed(), turret.hasHomeSwitch());
        telemetry.addData("Pose", seeded ? "Start pose set" : "Set AimConfig start pose");
        if (localizerError != null) telemetry.addData("Pinpoint", localizerError);
        if (useCamera() && !turret.cameraAvailable()) telemetry.addData("Limelight", "Not found: name it 'limelight'");
    }

    @Override public void start() {
        if (!turret.homed() && !turret.homing() && turret.hasHomeSwitch()) turret.startHoming();
        lastY = gamepad2.y;
        lastStart = gamepad2.start;
    }

    @Override public void loop() {
        if (gamepad2.y && !lastY) turret.tracker().select(!turret.tracker().audienceSelected(), System.nanoTime() / 1e9);
        lastY = gamepad2.y;
        if (gamepad2.start && !lastStart) turret.startHoming();
        lastStart = gamepad2.start;
        if (gamepad2.left_stick_button) turret.confirmForwardZero();

        double manual = Math.abs(gamepad2.right_stick_x) > 0.1 ? -gamepad2.right_stick_x * TurretConfig.MANUAL_POWER : 0;
        if (localizer != null && seeded) {
            localizer.update();
            Pose pose = localizer.pose();
            turret.update(pose.x(), pose.y(), pose.heading(), localizer.velocity().omega, manual, gamepad2.b);
            telemetry.addData("Robot (FTC x, y, deg)", "%.1f, %.1f, %.1f",
                    FieldFrame.ftcX(pose.x(), pose.y()), FieldFrame.ftcY(pose.x(), pose.y()),
                    Math.toDegrees(FieldFrame.ftcHeading(pose.heading())));
        } else {
            turret.update(Double.NaN, Double.NaN, Double.NaN, 0, manual, gamepad2.b);
            telemetry.addData("Pose", "Not available: manual turret only");
        }

        GoalTracker t = turret.tracker();
        telemetry.addData("Target", turret.targetName());
        telemetry.addData("Turret", turret.status());
        telemetry.addData("Angle / desired / error (deg)", "%.1f / %.1f / %.2f",
                turret.angleDegrees(), turret.desiredDegrees(), turret.errorDegrees());
        telemetry.addData("Distance (in)", "%.1f", turret.distanceToGoal());
        if (useCamera()) {
            telemetry.addData("Vision", turret.visionLocked() ? "LOCKED" : t.lastFrameNote());
            telemetry.addData("Selected seen / tags", "%s / %d", t.selectedSeen(), t.selectedTags());
            telemetry.addData("Other CELL seen", t.otherSeen());
            telemetry.addData("Seen tag row (FTC)", "%.1f, %.1f", t.observedX(), t.observedY());
            telemetry.addData("Configured tag row (FTC)", "%.1f, %.1f",
                    AimConfig.goalX(t.audienceSelected(), true), AimConfig.goalY());
            telemetry.addData("Correction (in)", "%.1f, %.1f", t.correctionX(), t.correctionY());
            telemetry.addData("Auto switches", t.autoSwitches());
        }
        telemetry.addData("Controls", "G2: Y switch, START home, right stick manual, hold B stop");
    }

    @Override public void stop() { if (turret != null) turret.shutdown(); }
}
