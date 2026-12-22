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
import org.firstinspires.ftc.teamcode.turret.CellObservation;
import org.firstinspires.ftc.teamcode.turret.FieldFrame;
import org.firstinspires.ftc.teamcode.turret.GoalTracker;
import org.firstinspires.ftc.teamcode.turret.OdometryAim;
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
        tracker.setCameraSwitching(true); // Modular Auto may have turned it off in the last OpMode.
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

    // ---------------------------------------------------------------- Camera-only tracking (no odometry)

    /**
     * Tracking holds its last target this long after the tags drop out of view, seconds. With a
     * robot heading the hold stays pointed at the goal while the robot turns; without one it does not.
     */
    public static final double TAG_LOST_S = 1.5, TAG_LOST_NO_HEADING_S = 0.5;
    /** Frames in a row the other CELL must read raised (while the locked one does not) to switch. */
    public static final int TAG_SWITCH_FRAMES = 3;

    /** Goal direction, turret angle + robot heading (radians), so it stays valid while the robot turns. */
    private double tagWorld = Double.NaN, tagRange = Double.NaN, tagSeenAt = Double.NEGATIVE_INFINITY;
    private double tagStamp = Double.NaN;
    private String tagNote = "No frame yet", lockNote = "-";
    /** 0 = audience CELL, 1 = far CELL of this alliance, -1 = none yet. */
    private int lockedCell = -1, switchVotes;
    // Recent turret angles, to aim from where the turret pointed when the frame was captured.
    private final double[] angleTimes = new double[64], angles = new double[64], headings = new double[64];
    private boolean useHeading;
    private int angleCount, angleHead;

    /**
     * One control step without a robot pose: aim at this alliance's raised CELL using the Limelight
     * alone. Use instead of {@link #update}, never both. Distance comes from the tags.
     *
     * @param track         true = follow the tags; false = only manual power
     * @param manualPower   operator override; nonzero takes over while held
     * @param inhibit       hold the turret still
     * @param robotHeading  robot heading from an IMU, radians counterclockwise; NaN if none
     * @param robotRate     robot turn rate, rad/s counterclockwise (0 if unknown)
     */
    public void trackTags(boolean track, double manualPower, boolean inhibit, double robotHeading, double robotRate) {
        double now = now();
        aiming = false;
        boolean hasHeading = Double.isFinite(robotHeading);
        if (hasHeading != useHeading) { angleCount = 0; tagWorld = Double.NaN; useHeading = hasHeading; }
        double heading = hasHeading ? robotHeading : 0;
        if (axis.homed()) recordAngle(now, axis.angle(), heading);
        double[] seen = readTags(now); // {bearing from turret at capture, range, capture time}
        if (seen != null) {
            tagSeenAt = now;
            tagRange = seen[1];
            // Turret angle + robot heading when the frame was captured, plus the bearing in it.
            double then = angleAt(seen[2], angles), headingThen = angleAt(seen[2], headings);
            // Without a zero there is no angle to aim at; axis.aim then reports why in status().
            tagWorld = axis.homed() && Double.isFinite(then) ? then + headingThen + seen[0] : Double.NaN;
        }
        boolean fresh = now - tagSeenAt <= (hasHeading ? TAG_LOST_S : TAG_LOST_NO_HEADING_S);
        double target = tagWorld - heading;
        desired = fresh ? target : Double.NaN;
        distance = fresh ? tagRange : Double.NaN;

        if (inhibit) axis.stop();
        else if (manualPower != 0 || !track) axis.manual(manualPower);
        else if (fresh) {
            // The robot turning one way means the turret must turn the other way at the same rate.
            axis.aim(target, hasHeading && Double.isFinite(robotRate) ? -robotRate : 0); // Stops if not homed/calibrated.
            aiming = axis.homed() && TurretConfig.calibrated();
        } else axis.stop();
    }

    /**
     * Reads a new frame and picks this alliance's CELL to aim at: the one whose tags read raised,
     * staying on the locked CELL unless the other one reads raised for several frames.
     * Returns {bearing (rad, counterclockwise from the barrel), range (in), capture time (s)} or null.
     */
    private double[] readTags(double now) {
        if (camera == null) { tagNote = "Limelight not found"; return null; }
        LLResult result = camera.getLatestResult();
        if (result == null || result.getPipelineIndex() != VisionConfig.PIPELINE
                || result.getStaleness() > VisionConfig.MAX_FRAME_AGE_MS) { tagNote = "No fresh frame"; return null; }
        double stamp = result.getTimestamp();
        if (stamp == tagStamp) return null;
        tagStamp = stamp;
        double captured = now - (result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency()) / 1000.0;

        List<TagSample> tags = new ArrayList<>();
        StringBuilder ids = new StringBuilder();
        for (FiducialResult tag : result.getFiducialResults()) {
            ids.append(tag.getFiducialId()).append(' ');
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            tags.add(new TagSample(tag.getFiducialId(), p.x, p.y, p.z, tag.getTargetXDegrees()));
        }
        if (tags.isEmpty()) {
            tagNote = String.format("Camera running, no AprilTag in view (pipeline %d, type %s)",
                    result.getPipelineIndex(), result.getPipelineType());
            return null;
        }

        String alliance = AimConfig.BLUE_ALLIANCE ? "blue" : "red";
        CellObservation.Result[] cells = {
                CellObservation.observe(tags, AimConfig.firstTag(true)),
                CellObservation.observe(tags, AimConfig.firstTag(false)),
        };
        int pick = pickCell(cells);
        if (pick < 0) {
            if (VisionConfig.TRACK_ANY_TAG) return anyTag(tags, ids, captured);
            tagNote = "Seeing IDs " + ids.toString().trim() + ", none are " + alliance + " CELL tags (check alliance)";
            return null;
        }
        CellObservation.Result cell = cells[pick];
        lockNote = (pick == 0 ? "AUDIENCE" : "FAR") + " CELL, reads " + (cell.raised() ? "RAISED"
                : cell.lowered() ? "lowered" : "unknown") + ", " + cell.tagCount + " tag(s)";
        tagNote = "Tracking " + alliance + " " + lockNote + " | IDs " + ids.toString().trim();
        return new double[]{Math.atan2(cell.left, cell.forward), Math.hypot(cell.forward, cell.left), captured};
    }

    private int pickCell(CellObservation.Result[] cells) {
        boolean[] raised = new boolean[2];
        for (int i = 0; i < 2; i++) raised[i] = cells[i] != null && cells[i].raised();
        if (lockedCell < 0 || cells[lockedCell] == null) {
            // Nothing locked, or the locked CELL is out of view: take a raised one, else the bigger view.
            switchVotes = 0;
            int pick = raised[0] != raised[1] ? (raised[0] ? 0 : 1)
                    : cells[0] == null ? (cells[1] == null ? -1 : 1)
                    : cells[1] == null ? 0 : cells[1].tagCount > cells[0].tagCount ? 1 : 0;
            if (pick >= 0) lockedCell = pick;
            return pick;
        }
        int other = 1 - lockedCell;
        if (raised[other] && !raised[lockedCell]) {
            if (++switchVotes >= TAG_SWITCH_FRAMES) {
                lockedCell = other;
                switchVotes = 0;
            }
        } else switchVotes = 0;
        return lockedCell;
    }

    /** TRACK_ANY_TAG test mode: average bearing of every visible tag. */
    private double[] anyTag(List<TagSample> tags, StringBuilder ids, double captured) {
        double f = 0, l = 0;
        for (TagSample tag : tags) {
            double[] p = CellObservation.toTurret(tag);
            f += p[0];
            l += p[1];
        }
        tagNote = "Tracking IDs " + ids.toString().trim() + " (not this alliance's CELL tags: TRACK_ANY_TAG)";
        lockNote = "any tag";
        return new double[]{Math.atan2(l, f), Math.hypot(f, l) / tags.size(), captured};
    }

    private void recordAngle(double time, double angle, double heading) {
        // Unwrap the heading so interpolation never crosses the +/-180 jump.
        if (angleCount > 0) {
            double last = headings[(angleHead - 1 + headings.length) % headings.length];
            heading = last + OdometryAim.wrap(heading - last);
        }
        angleTimes[angleHead] = time;
        angles[angleHead] = angle;
        headings[angleHead] = heading;
        angleHead = (angleHead + 1) % angles.length;
        angleCount = Math.min(angleCount + 1, angles.length);
    }

    /** {@code angles} or {@code headings} at {@code time}, interpolated; the newest if out of range. */
    private double angleAt(double time, double[] angles) {
        if (angleCount == 0) return Double.NaN;
        int newest = (angleHead - 1 + angles.length) % angles.length;
        if (time >= angleTimes[newest]) return angles[newest];
        for (int k = 1; k < angleCount; k++) {
            int i = (newest - k + angles.length) % angles.length, j = (i + 1) % angles.length;
            if (angleTimes[i] <= time) {
                double span = angleTimes[j] - angleTimes[i];
                return span <= 0 ? angles[i] : angles[i] + (angles[j] - angles[i]) * (time - angleTimes[i]) / span;
            }
        }
        return angles[(newest - angleCount + 1 + angles.length) % angles.length];
    }

    public String tagNote() { return tagNote; }
    /** Which CELL camera tracking is locked on and how it reads. */
    public String lockNote() { return lockNote; }
    public boolean tagsInView() { return now() - tagSeenAt <= (useHeading ? TAG_LOST_S : TAG_LOST_NO_HEADING_S); }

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

    /** Explicit INIT-only correction when the operator has aligned the barrel with robot forward. */
    public void setForwardInInit() { axis.confirmForwardZero(); }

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
