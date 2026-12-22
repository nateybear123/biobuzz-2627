package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.config.VisionConfig;

import java.util.ArrayDeque;
import java.util.Iterator;
import java.util.List;

/**
 * Chooses which CELL to aim at and fuses camera sightings with odometry.
 *
 * Odometry alone always gives an aim. Each accepted camera frame measures where the selected CELL's
 * tag row really is relative to the turret; the difference from the known field position is the
 * odometry error at that moment. A smoothed copy of that error, {@code correction}, shifts the aim
 * point and the distance. It belongs to the selected CELL only and is cleared on every switch,
 * because a heading or encoder error shows up as a different translation for each CELL.
 *
 * All positions are in the FTC field frame. Times are seconds on one monotonic clock.
 */
public final class GoalTracker {
    /** A fresh camera frame: its tags and the time the image was captured. */
    public static final class Frame {
        public final double captureTime;
        public final List<TagSample> tags;

        public Frame(double captureTime, List<TagSample> tags) {
            this.captureTime = captureTime;
            this.tags = tags;
        }
    }

    private static final class Sample {
        final double t, x, y, heading, turret, headingRate, turretRate;

        Sample(double t, double x, double y, double heading, double turret, double headingRate, double turretRate) {
            this.t = t; this.x = x; this.y = y; this.heading = heading; this.turret = turret;
            this.headingRate = headingRate; this.turretRate = turretRate;
        }
    }

    private final ArrayDeque<Sample> history = new ArrayDeque<>();
    private boolean audience;
    private double correctionX, correctionY;
    private double lastAccepted = Double.NaN, lastDecay = Double.NaN;
    private double pendingX = Double.NaN, pendingY = Double.NaN;
    private int pendingCount;
    private double candidateSince = Double.NaN, lastEvidence = Double.NaN;
    private double manualHoldUntil = Double.NEGATIVE_INFINITY, autoHoldUntil = Double.NEGATIVE_INFINITY;
    private int autoSwitches;
    private boolean cameraSwitching = true;
    private double selectedRaisedAt = Double.NaN, selectedLoweredAt = Double.NaN;

    // Diagnostics for telemetry and calibration.
    private double observedX = Double.NaN, observedY = Double.NaN;
    private CellObservation.Orientation selectedSeen, otherSeen;
    private int selectedTags;
    private String lastFrameNote = "No frame yet";

    /** Start of an OpMode: choose the starting CELL and forget everything else. */
    public void reset(boolean audienceCell) {
        history.clear();
        manualHoldUntil = Double.NEGATIVE_INFINITY;
        autoHoldUntil = Double.NEGATIVE_INFINITY;
        autoSwitches = 0;
        lastDecay = Double.NaN;
        setTarget(audienceCell);
    }

    /** Driver choice. Blocks automatic switching for MANUAL_HOLD_S. */
    public void select(boolean audienceCell, double now) {
        setTarget(audienceCell);
        manualHoldUntil = now + VisionConfig.MANUAL_HOLD_S;
    }

    private void setTarget(boolean audienceCell) {
        audience = audienceCell;
        correctionX = 0;
        correctionY = 0;
        lastAccepted = Double.NaN;
        pendingX = Double.NaN;
        pendingY = Double.NaN;
        pendingCount = 0;
        candidateSince = Double.NaN;
        lastEvidence = Double.NaN;
        selectedRaisedAt = Double.NaN;
        selectedLoweredAt = Double.NaN;
        observedX = Double.NaN;
        observedY = Double.NaN;
    }

    /** The robot pose was reset by hand: old history and drift correction no longer apply. */
    public void poseReset() {
        history.clear();
        correctionX = 0;
        correctionY = 0;
        lastAccepted = Double.NaN;
        pendingCount = 0;
    }

    /** Call every loop, before {@link #update}. {@code turret} is NaN while the turret is not homed. */
    public void record(double t, double x, double y, double heading, double turret) {
        double headingRate = 0, turretRate = 0;
        Sample prev = history.peekLast();
        if (prev != null && t - prev.t > 1e-4) {
            headingRate = OdometryAim.wrap(heading - prev.heading) / (t - prev.t);
            turretRate = (turret - prev.turret) / (t - prev.t);
        }
        history.addLast(new Sample(t, x, y, heading, turret, headingRate, turretRate));
        while (history.size() > 2 && history.peekFirst().t < t - VisionConfig.POSE_HISTORY_S) history.removeFirst();
    }

    /** Process a fresh frame if there is one (null otherwise), then age the correction. */
    public void update(double now, Frame frame) { update(now, frame, true); }

    /**
     * @param fuse false: use the frame only to detect HIVE tips and for calibration telemetry,
     *             without changing the aim.
     */
    public void update(double now, Frame frame, boolean fuse) {
        if (frame != null) process(frame, now, fuse);
        decay(now);
    }

    private void decay(double now) {
        if (Double.isFinite(lastDecay) && !locked(now) && VisionConfig.CORRECTION_HALF_LIFE_S > 0) {
            double factor = Math.pow(0.5, (now - lastDecay) / VisionConfig.CORRECTION_HALF_LIFE_S);
            correctionX *= factor;
            correctionY *= factor;
        }
        lastDecay = now;
    }

    private void process(Frame frame, double now, boolean fuse) {
        CellObservation.Result selected = CellObservation.observe(frame.tags, AimConfig.firstTag(audience));
        CellObservation.Result other = CellObservation.observe(frame.tags, AimConfig.firstTag(!audience));
        if (selected != null && selected.lowered()) selectedLoweredAt = now;
        selectedSeen = selected == null ? null : selected.orientation;
        otherSeen = other == null ? null : other.orientation;
        selectedTags = selected == null ? 0 : selected.tagCount;

        if (checkTip(selected, other, now)) {
            lastFrameNote = "Switched CELL (HIVE tipped)";
            return;
        }
        if (selected == null) { lastFrameNote = "Selected CELL not in view"; return; }
        if (selected.lowered()) { lastFrameNote = "Selected CELL reads lowered"; return; }
        if (selected.raised()) selectedRaisedAt = now;
        // One tag cannot tell raised from lowered, and a wrong guess shifts the center ~13 in.
        if (selected.tagCount < 2 && !(now - selectedRaisedAt <= VisionConfig.SINGLE_TAG_TRUST_S)) {
            lastFrameNote = "One tag, CELL not recently seen raised";
            return;
        }

        Sample s = at(frame.captureTime);
        if (s == null || !Double.isFinite(s.turret)) { lastFrameNote = "No pose/turret history"; return; }
        double maxRate = Math.toRadians(VisionConfig.MAX_FUSION_RATE_DEG);
        if (!(Math.abs(s.headingRate) <= maxRate) || !(Math.abs(s.turretRate) <= maxRate)) {
            lastFrameNote = "Spinning too fast to trust frame";
            return;
        }

        double angle = s.heading + s.turret;
        observedX = OdometryAim.pivotX(s.x, s.heading) + selected.forward * Math.cos(angle) - selected.left * Math.sin(angle);
        observedY = OdometryAim.pivotY(s.y, s.heading) + selected.forward * Math.sin(angle) + selected.left * Math.cos(angle);
        if (!fuse) { lastFrameNote = "Seen; camera not fused (odometry only)"; return; }
        double errorX = AimConfig.goalX(audience, true) - observedX;
        double errorY = AimConfig.goalY() - observedY;

        if (Math.hypot(errorX - correctionX, errorY - correctionY) > VisionConfig.REJECT_INNOVATION) {
            if (pendingCount == 0 || Math.hypot(errorX - pendingX, errorY - pendingY) > VisionConfig.REJECT_INNOVATION / 2) {
                pendingX = errorX;
                pendingY = errorY;
                pendingCount = 1;
            } else {
                pendingCount++;
            }
            if (pendingCount < VisionConfig.JUMP_CONFIRM_FRAMES) {
                lastFrameNote = "Large disagreement, confirming";
                return;
            }
            correctionX = errorX;
            correctionY = errorY;
        } else {
            double gain = VisionConfig.FUSION_GAIN * (selected.tagCount >= 2 ? 1 : VisionConfig.SINGLE_TAG_GAIN_SCALE);
            correctionX += gain * (errorX - correctionX);
            correctionY += gain * (errorY - correctionY);
        }
        pendingCount = 0;
        double size = Math.hypot(correctionX, correctionY);
        if (size > VisionConfig.MAX_CORRECTION) {
            correctionX *= VisionConfig.MAX_CORRECTION / size;
            correctionY *= VisionConfig.MAX_CORRECTION / size;
        }
        lastAccepted = now;
        lastFrameNote = "Accepted (" + selected.tagCount + " tags)";
    }

    /**
     * false: the camera never switches the CELL and never reports a suspected tip (it can still
     * correct the aim). Modular Auto turns it off; Turret.initialize turns it back on for the next OpMode.
     */
    public void setCameraSwitching(boolean enabled) {
        cameraSwitching = enabled;
        if (!enabled) candidateSince = Double.NaN;
    }

    public boolean cameraSwitching() { return cameraSwitching; }

    /** Returns true if this frame completed a switch to the other CELL. */
    private boolean checkTip(CellObservation.Result selected, CellObservation.Result other, double now) {
        if (!cameraSwitching) return false;
        boolean selectedRaised = selected != null && selected.raised();
        boolean evidence = (selected != null && selected.lowered()) || (other != null && other.raised() && !selectedRaised);
        if (selectedRaised) candidateSince = Double.NaN;
        if (!evidence) {
            if (Double.isFinite(candidateSince) && now - lastEvidence > VisionConfig.SWITCH_CONFIRM_S) candidateSince = Double.NaN;
            return false;
        }
        // Evidence must be continuous: a stale candidate from long ago starts over.
        if (Double.isFinite(candidateSince) && now - lastEvidence > VisionConfig.SWITCH_CONFIRM_S) candidateSince = Double.NaN;
        lastEvidence = now;
        if (now < manualHoldUntil || now < autoHoldUntil) return false;
        if (!Double.isFinite(candidateSince)) { candidateSince = now; return false; }
        if (now - candidateSince < VisionConfig.SWITCH_CONFIRM_S) return false;
        setTarget(!audience);
        autoHoldUntil = now + VisionConfig.AUTO_HOLD_S;
        autoSwitches++;
        return true;
    }

    /** Pose history interpolated at time t; the nearest end if t is outside the buffer. */
    private Sample at(double t) {
        if (history.isEmpty() || !Double.isFinite(t)) return history.peekLast();
        Sample before = null;
        Iterator<Sample> it = history.iterator();
        while (it.hasNext()) {
            Sample s = it.next();
            if (s.t >= t) {
                if (before == null) return s;
                double k = (t - before.t) / (s.t - before.t);
                return new Sample(t,
                        before.x + k * (s.x - before.x),
                        before.y + k * (s.y - before.y),
                        before.heading + k * OdometryAim.wrap(s.heading - before.heading),
                        before.turret + k * (s.turret - before.turret),
                        s.headingRate, s.turretRate);
            }
            before = s;
        }
        return before;
    }

    // ---------------------------------------------------------------- Outputs

    public boolean audienceSelected() { return audience; }
    public double targetX() { return AimConfig.goalX(audience, false) - correctionX; }
    public double targetY() { return AimConfig.goalY() - correctionY; }

    /** Turret angle relative to robot forward that points at the selected CELL. */
    public double bearing(double x, double y, double heading) {
        return OdometryAim.bearing(x, y, heading, targetX(), targetY()) + Math.toRadians(TurretConfig.AIM_TRIM_DEG);
    }

    public double distance(double x, double y, double heading) {
        return OdometryAim.distance(x, y, heading, targetX(), targetY());
    }

    public boolean locked(double now) {
        return Double.isFinite(lastAccepted) && now - lastAccepted <= VisionConfig.LOCK_TIMEOUT_S;
    }

    public double correctionX() { return correctionX; }
    public double correctionY() { return correctionY; }
    /** Where the camera last saw the selected tag row, using raw odometry. For calibration. */
    public double observedX() { return observedX; }
    public double observedY() { return observedY; }
    public CellObservation.Orientation selectedSeen() { return selectedSeen; }
    public CellObservation.Orientation otherSeen() { return otherSeen; }
    public int selectedTags() { return selectedTags; }
    public int autoSwitches() { return autoSwitches; }
    /**
     * The camera currently sees evidence of a HIVE tip that has not yet been confirmed (the
     * selected CELL reads lowered, or the other one reads raised). Used by AUTO to pause feeding.
     */
    /** Last time the selected CELL was seen RAISED (NaN = not since it was selected). */
    public double selectedRaisedAt() { return selectedRaisedAt; }
    /** Last time the selected CELL was seen LOWERED (NaN = not since it was selected). */
    public double selectedLoweredAt() { return selectedLoweredAt; }

    /**
     * AUTO: assume the HIVE tipped without having seen it (scoring into the raised CELL tips it).
     * Camera evidence overrides it from holdUntil on (before that the HIVE may still be tipping, so
     * what the camera sees is stale). Not counted in {@link #autoSwitches} (those are camera-seen tips).
     */
    public void assumeTip(double now, double holdUntil) {
        setTarget(!audience);
        autoHoldUntil = holdUntil;
    }

    public boolean tipSuspected(double now) {
        return Double.isFinite(candidateSince) && now - lastEvidence <= VisionConfig.SWITCH_CONFIRM_S;
    }
    public String lastFrameNote() { return lastFrameNote; }
}
