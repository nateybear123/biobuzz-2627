package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.config.VisionConfig;

import com.pedropathing.ivy.Command;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.turret.AimConfig;
import org.firstinspires.ftc.teamcode.turret.FieldFrame;
import org.firstinspires.ftc.teamcode.turret.GoalTracker;
import org.firstinspires.ftc.teamcode.turret.TagSample;
import org.firstinspires.ftc.teamcode.turret.TurretAxis;

import java.util.ArrayList;
import java.util.List;

import dev.nextftc.robot.Mechanism;

/**
 * Turret auto-aim. Call {@link #update} once per loop with the Pedro follower pose; it is the
 * only thing that writes the turret motor. Do not also schedule commands that set turret power.
 */
public class Turret implements Mechanism {
    public enum Mode { MANUAL, ODOMETRY, ODOMETRY_AND_CAMERA }

    private TurretAxis axis;
    private Limelight3A camera;
    private final GoalTracker tracker = new GoalTracker();
    private Mode mode = Mode.ODOMETRY;
    private double lastFrameStamp = Double.NaN;
    private double desired = Double.NaN, distance = Double.NaN;
    private boolean poseValid, aiming;

    private static double now() { return System.nanoTime() / 1e9; }

    public void initialize(HardwareMap map) {
        axis = new TurretAxis(map);
        camera = map.tryGet(Limelight3A.class, "limelight");
        if (camera != null) {
            // Start once; switching pipelines and starting costs hundreds of milliseconds.
            camera.pipelineSwitch(VisionConfig.PIPELINE);
            camera.setPollRateHz(100);
            camera.start();
        }
        mode = camera != null && VisionConfig.CAMERA_CALIBRATED ? Mode.ODOMETRY_AND_CAMERA : Mode.ODOMETRY;
        lastFrameStamp = Double.NaN;
        resetTarget();
    }

    /** Back to the alliance's starting CELL, e.g. after changing alliance in INIT. */
    public void resetTarget() { tracker.reset(AimConfig.startAudienceRaised()); }

    /**
     * One control step.
     *
     * @param pedroX       follower pose, Pedro frame, inches (NaN if unknown)
     * @param headingRate  robot turn rate, rad/s, counterclockwise positive
     * @param manualPower  operator override; nonzero takes over from auto-aim
     * @param inhibit      hold the turret still
     */
    public void update(double pedroX, double pedroY, double pedroHeading, double headingRate,
                       double manualPower, boolean inhibit) {
        double now = now();
        double x = FieldFrame.ftcX(pedroX, pedroY);
        double y = FieldFrame.ftcY(pedroX, pedroY);
        double h = FieldFrame.ftcHeading(pedroHeading);
        poseValid = Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h);

        aiming = false;
        if (axis.homingActive()) {
            if (inhibit) axis.cancelHoming(); else axis.updateHoming(now);
            desired = Double.NaN;
            return;
        }

        if (poseValid) tracker.record(now, x, y, h, axis.homed() ? axis.angle() : Double.NaN);
        // Frames are always read: tip detection works in every mode. Only camera mode moves the aim.
        tracker.update(now, poseValid ? readFrame(now) : null, mode == Mode.ODOMETRY_AND_CAMERA);
        desired = poseValid ? tracker.bearing(x, y, h) : Double.NaN;
        distance = poseValid ? tracker.distance(x, y, h) : Double.NaN;

        if (inhibit) axis.stop();
        else if (mode == Mode.MANUAL || manualPower != 0) axis.manual(manualPower);
        else if (!poseValid) axis.stop();
        else {
            axis.aim(desired, Double.isFinite(headingRate) ? -headingRate : 0);
            aiming = true;
        }
    }

    private GoalTracker.Frame readFrame(double now) {
        if (camera == null) return null;
        LLResult result = camera.getLatestResult();
        if (result == null || !result.isValid() || result.getPipelineIndex() != VisionConfig.PIPELINE
                || result.getStaleness() > VisionConfig.MAX_FRAME_AGE_MS) return null;
        double stamp = result.getTimestamp();
        if (stamp == lastFrameStamp) return null; // Same frame as last loop.
        lastFrameStamp = stamp;
        double ageMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
        List<TagSample> tags = new ArrayList<>();
        for (FiducialResult tag : result.getFiducialResults()) {
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            tags.add(new TagSample(tag.getFiducialId(), p.x, p.y, p.z, tag.getTargetXDegrees()));
        }
        return new GoalTracker.Frame(now - ageMs / 1000.0, tags);
    }

    // ---------------------------------------------------------------- Commands and controls

    public Command switchTarget() {
        return instant(() -> tracker.select(!tracker.audienceSelected(), now()));
    }

    public Command setModeCommand(Mode requested) { return instant(() -> setMode(requested)); }

    /** Camera mode is refused until VisionConfig.CAMERA_CALIBRATED; tips are still detected. */
    public void setMode(Mode requested) { setMode(requested, false); }

    /** {@code allowUncalibrated}: only for the vision test OpMode while calibrating. */
    public void setMode(Mode requested, boolean allowUncalibrated) {
        boolean camOk = camera != null && (VisionConfig.CAMERA_CALIBRATED || allowUncalibrated);
        mode = requested == Mode.ODOMETRY_AND_CAMERA && !camOk ? Mode.ODOMETRY : requested;
        axis.stop();
    }

    /** Odometry was reset by hand; drop camera corrections tied to the old pose. */
    public void poseReset() { tracker.poseReset(); }

    /**
     * Re-read the absolute encoder (no motion), or without one start a limit-switch sweep. A sweep
     * is for INIT before the match only, never the AUTO-to-TELEOP gap (G403).
     */
    public Command home() { return instant(this::startHoming); }
    public boolean startHoming() { return axis.startHoming(now()); }

    /** INIT loop: run a homing sweep the operator started, otherwise hold still. */
    public void initLoop(boolean cancel) {
        if (axis.homingActive() && !cancel) axis.updateHoming(now());
        else { axis.cancelHoming(); axis.stop(); }
    }

    /**
     * Hand zero: the barrel is pointing at robot forward. Accepted when there is no switch or
     * absolute encoder, or the turret is not homed, so it never overwrites a good sensor zero.
     */
    public void confirmForwardZero() {
        if (axis.hasAbsolute() && axis.homed()) return;
        if (!axis.hasHomeSwitch() || !axis.homed()) axis.confirmForwardZero();
    }

    public void stopImmediately() { if (axis != null) axis.stop(); }

    public void shutdown() {
        stopImmediately();
        if (camera != null) camera.stop();
    }

    // ---------------------------------------------------------------- Status

    public Mode getMode() { return mode; }
    public boolean homed() { return axis.homed(); }
    public boolean homing() { return axis.homingActive(); }
    public boolean hasHomeSwitch() { return axis.hasHomeSwitch(); }
    public boolean hasAbsolute() { return axis.hasAbsolute(); }
    public boolean cameraAvailable() { return camera != null; }
    public String status() { return axis.status(); }
    public String targetName() {
        return (AimConfig.BLUE_ALLIANCE ? "BLUE " : "RED ") + (tracker.audienceSelected() ? "AUDIENCE" : "FAR");
    }
    public boolean visionLocked() { return mode == Mode.ODOMETRY_AND_CAMERA && tracker.locked(now()); }

    /** Horizontal inches from the turret pivot to the selected CELL opening; NaN without a pose. */
    public double distanceToGoal() { return distance; }
    public double angleDegrees() { return axis.homed() ? Math.toDegrees(axis.angle()) : Double.NaN; }
    public double desiredDegrees() { return Math.toDegrees(desired); }
    public double errorDegrees() { return Math.toDegrees(axis.lastError()); }
    /** Angle the controller is driving to this loop (desired, moved inside the cable limits). */
    public double targetDegrees() { return angleDegrees() + errorDegrees(); }
    public double motorPower() { return axis == null ? 0 : axis.power(); }

    public boolean aligned() {
        double error = axis.lastError();
        return aiming && Double.isFinite(error) && Math.abs(error) <= Math.toRadians(TurretConfig.READY_TOLERANCE_DEG);
    }

    public boolean readyToShoot(Flywheel flywheel) {
        return aligned() && flywheel.getGoalVelocity() > 0 && flywheel.isAtSpeed();
    }

    public GoalTracker tracker() { return tracker; }
}
