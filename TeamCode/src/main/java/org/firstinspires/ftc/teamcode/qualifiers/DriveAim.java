package org.firstinspires.ftc.teamcode.qualifiers;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.DriveConfig;
import org.firstinspires.ftc.teamcode.dashboard.PedroDrawing;
import org.firstinspires.ftc.teamcode.dashboard.PoseHistory;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.GuardedLocalizer;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.turret.AimConfig;
import org.firstinspires.ftc.teamcode.turret.FieldFrame;

/**
 * Shared TeleOp plumbing: builds the Pedro follower, picks the alliance and seeds the start pose
 * during INIT, drives field-centric, and feeds the pose to the turret.
 */
public final class DriveAim {
    private final Follower follower;
    private final String error;
    private final PoseHistory history = new PoseHistory();
    private boolean poseSeeded, headingSet;
    private String poseSource = "None";
    private boolean lastSelect, lastReset, lastHeadingReset, lastAtStart, poseResetPending;
    /**
     * The pose INIT seeded (AUTO hand-off or configured start), kept until PLAY. The robot may not
     * move in INIT, so if the Pinpoint reports anything else it dropped or reset the pose: re-apply it.
     */
    private Pose seed;
    private int seedReapplied;
    /** When the seed was last written; the Pinpoint gets a moment to report it before it is checked. */
    private double seedWrittenAt = Double.NEGATIVE_INFINITY;
    private static final double SEED_SETTLE_S = 0.3;
    // Last stick commands after DriveConfig scaling and acceleration limiting.
    private double lastForward, lastStrafe, lastTurn, lastDriveTime = Double.NaN;

    public DriveAim(HardwareMap hardwareMap) {
        Follower created = null;
        String problem = null;
        try {
            created = Constants.create(hardwareMap);
        } catch (RuntimeException e) {
            problem = "Pedro follower failed: " + e.getMessage();
        }
        follower = created;
        error = problem;
        seedPose(true);
    }

    public boolean ready() { return follower != null; }
    public String error() { return error; }
    public Follower follower() { return follower; }
    public boolean poseSeeded() { return poseSeeded; }
    public String poseSource() {
        String source = seedReapplied == 0 ? poseSource
                : poseSource + " | PINPOINT LOST THE POSE, re-applied x" + seedReapplied + " (check its cable)";
        int badReads = GuardedLocalizer.rejectedReads();
        return badReads == 0 ? source : source + " | Pinpoint failed " + badReads + " reads since the app started (check its cable)";
    }

    public String poseCoordinates() {
        if (follower == null) return "Unavailable";
        Pose pose = follower.pose();
        return String.format("Pedro x %.1f, y %.1f, heading %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    /**
     * INIT, no motors move. The supplied gamepad D-pad left picks RED, right picks BLUE (red stands on the
     * audience's left). X / square means "the robot is sitting at its start pose": it discards any
     * pose left by AUTO and uses the configured one.
     */
    public void initLoop(Gamepad operator, Turret turret) {
        boolean select = operator.dpad_left || operator.dpad_right;
        if (select && !lastSelect) {
            boolean blue = operator.dpad_right;
            if (blue != AimConfig.BLUE_ALLIANCE) {
                AimConfig.BLUE_ALLIANCE = blue;
                turret.resetTarget();
            }
            if (!PoseStorage.has()) seedPose(false); // Keep a pose handed over by AUTO.
        }
        lastSelect = select;
        boolean atStart = operator.x;
        if (atStart && !lastAtStart) {
            PoseStorage.clear();
            seedPose(false);
        }
        lastAtStart = atStart;
        // Localizer only: follower.update() would also command the drivetrain.
        if (follower != null) {
            follower.localizer.update();
            keepSeed(false);
        }
        draw();
    }

    /** INIT: the Pinpoint must still report the seeded pose; if it does not, write it again. */
    private void keepSeed(boolean force) {
        if (seed == null || !poseSeeded || (!force && System.nanoTime() / 1e9 - seedWrittenAt < SEED_SETTLE_S)) return;
        Pose p = follower.pose();
        double headingOff = Math.abs(Math.toDegrees(Math.atan2(Math.sin(p.heading() - seed.heading()),
                Math.cos(p.heading() - seed.heading()))));
        if (Math.hypot(p.x() - seed.x(), p.y() - seed.y()) <= 1.0 && headingOff <= 2.0) return;
        writeSeed();
        seedReapplied++;
        poseResetPending = true;
    }

    private void writeSeed() {
        follower.setPose(seed);
        seedWrittenAt = System.nanoTime() / 1e9;
    }

    /** Use the pose left by AUTO if there is one, otherwise the configured start pose. */
    private void seedPose(boolean preferStored) {
        if (follower == null) return;
        if (preferStored && PoseStorage.has()) {
            seed = PoseStorage.get();
            writeSeed();
            poseSeeded = true;
            poseSource = String.format("From AUTO (%.1f, %.1f, %.0f deg) (INIT X / square: use start pose instead)",
                    seed.x(), seed.y(), Math.toDegrees(seed.heading()));
            poseResetPending = true;
        } else if (AimConfig.startPoseSet()) {
            setFtcPose(AimConfig.startX(), AimConfig.startY(), AimConfig.startHeading());
            poseSource = "Configured start";
        } else {
            seed = null;
            poseSeeded = false;
            poseSource = "Set AimConfig start pose";
        }
    }

    private void setFtcPose(double x, double y, double heading) {
        seed = new Pose(FieldFrame.pedroX(x, y), FieldFrame.pedroY(x, y), FieldFrame.pedroHeading(heading));
        writeSeed();
        poseSeeded = true;
        poseResetPending = true;
    }

    /**
     * One drive step. Field-centric: stick up drives away from your own alliance wall.
     * gamepad1 BACK re-applies the configured start pose (park the robot there first).
     * gamepad1 both stick buttons: the robot is facing straight away from your alliance wall now;
     * resets only the heading, keeping x and y.
     */
    public void drive(Gamepad driver) {
        if (follower == null) return;
        if (seed != null) {
            // Last check at PLAY, then the robot may move.
            follower.localizer.update();
            keepSeed(true);
            seed = null;
        }
        boolean reset = driver.back;
        if (reset && !lastReset && AimConfig.startPoseSet()) {
            setFtcPose(AimConfig.startX(), AimConfig.startY(), AimConfig.startHeading());
            poseSource = "Reset by driver";
        }
        lastReset = reset;
        boolean headingReset = driver.left_stick_button && driver.right_stick_button;
        if (headingReset && !lastHeadingReset) resetHeading();
        lastHeadingReset = headingReset;

        // Pedro: +strafe is left and +turn is counterclockwise; gamepad X axes are + to the right.
        double forward = -driver.left_stick_y * DriveConfig.DRIVE_SPEED;
        double strafe = -driver.left_stick_x * DriveConfig.DRIVE_SPEED;
        double turn = -driver.right_stick_x * DriveConfig.TURN_SPEED;
        double now = System.nanoTime() / 1e9;
        double maxStep = DriveConfig.MAX_ACCEL > 0 && Double.isFinite(lastDriveTime)
                ? DriveConfig.MAX_ACCEL * (now - lastDriveTime) : Double.POSITIVE_INFINITY;
        forward = lastForward = slew(lastForward, forward, maxStep);
        strafe = lastStrafe = slew(lastStrafe, strafe, maxStep);
        turn = lastTurn = slew(lastTurn, turn, maxStep);
        lastDriveTime = now;
        // Without a known start heading, field-centric would point "forward" anywhere: drive robot-centric.
        double frameHeading = poseSeeded || headingSet ? follower.pose().heading() - awayHeading() : 0;
        DrivePowers powers = ManualDrive.fieldCentric(forward, strafe, turn, frameHeading);
        follower.manual(powers);
        follower.update();
        draw();
    }

    /** Direction "away from my wall" in the Pedro frame: +Y in FTC for red, -Y for blue. */
    private static double awayHeading() {
        return FieldFrame.pedroHeading(AimConfig.BLUE_ALLIANCE ? -Math.PI / 2 : Math.PI / 2);
    }

    /** The robot faces straight away from its alliance wall: fix the heading, keep x and y. */
    private void resetHeading() {
        Pose pose = follower.pose();
        follower.setPose(new Pose(pose.x(), pose.y(), awayHeading()));
        headingSet = true;
        poseResetPending = true; // Camera corrections were tied to the old heading.
        poseSource = poseSeeded ? "Heading reset by driver" : "Heading reset by driver (no position: turret manual only)";
    }

    /** Move from {@code last} toward {@code target} by at most {@code maxStep}. */
    private static double slew(double last, double target, double maxStep) {
        if (!Double.isFinite(target)) return 0;
        return last + Math.max(-maxStep, Math.min(maxStep, target - last));
    }

    /** Slothboard field: robot, heading, trail and any path being followed. Needs a known pose. */
    private void draw() {
        if (follower != null && poseSeeded) PedroDrawing.drawFollower(follower, history);
    }

    /** Hand the current pose to the turret. Without a seeded pose the turret only takes manual input. */
    public void aim(Turret turret, double manualPower, boolean inhibit) {
        if (poseResetPending) {
            turret.poseReset();
            poseResetPending = false;
        }
        if (follower == null || !poseSeeded) {
            turret.update(Double.NaN, Double.NaN, Double.NaN, 0, manualPower, inhibit);
            return;
        }
        Pose pose = follower.pose();
        turret.update(pose.x(), pose.y(), pose.heading(), follower.velocity().omega, manualPower, inhibit);
    }

    /** End of TeleOp: the AUTO hand-off pose has been used, so the next run starts fresh. */
    public void stop() {
        PoseStorage.clear();
        if (follower != null) follower.stop();
    }
}
