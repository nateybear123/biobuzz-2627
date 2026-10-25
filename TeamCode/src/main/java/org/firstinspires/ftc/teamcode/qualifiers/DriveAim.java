package org.firstinspires.ftc.teamcode.qualifiers;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;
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
    private boolean poseSeeded;
    private String poseSource = "None";
    private boolean lastSelect, lastReset, lastAtStart, poseResetPending;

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
    public String poseSource() { return poseSource; }

    /**
     * INIT, no motors move. gamepad2 D-pad left picks RED, right picks BLUE (red stands on the
     * audience's left). gamepad2 X means "the robot is sitting at its start pose": it discards any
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
        if (follower != null) follower.localizer.update();
    }

    /** Use the pose left by AUTO if there is one, otherwise the configured start pose. */
    private void seedPose(boolean preferStored) {
        if (follower == null) return;
        if (preferStored && PoseStorage.has()) {
            follower.setPose(PoseStorage.get());
            poseSeeded = true;
            poseSource = "From AUTO (G2 X: robot is at start pose instead)";
            poseResetPending = true;
        } else if (AimConfig.startPoseSet()) {
            setFtcPose(AimConfig.startX(), AimConfig.startY(), AimConfig.startHeading());
            poseSource = "Configured start";
        } else {
            poseSeeded = false;
            poseSource = "Set AimConfig start pose";
        }
    }

    private void setFtcPose(double x, double y, double heading) {
        follower.setPose(new Pose(FieldFrame.pedroX(x, y), FieldFrame.pedroY(x, y), FieldFrame.pedroHeading(heading)));
        poseSeeded = true;
        poseResetPending = true;
    }

    /**
     * One drive step. Field-centric: stick up drives away from your own alliance wall.
     * gamepad1 BACK re-applies the configured start pose (park the robot there first).
     */
    public void drive(Gamepad driver) {
        if (follower == null) return;
        boolean reset = driver.back;
        if (reset && !lastReset && AimConfig.startPoseSet()) {
            setFtcPose(AimConfig.startX(), AimConfig.startY(), AimConfig.startHeading());
            poseSource = "Reset by driver";
        }
        lastReset = reset;

        // Pedro: +strafe is left and +turn is counterclockwise; gamepad X axes are + to the right.
        double forward = -driver.left_stick_y, strafe = -driver.left_stick_x, turn = -driver.right_stick_x;
        // Direction "away from my wall" in the Pedro frame: +Y in FTC for red, -Y for blue.
        double away = FieldFrame.pedroHeading(AimConfig.BLUE_ALLIANCE ? -Math.PI / 2 : Math.PI / 2);
        // Without a known start heading, field-centric would point "forward" anywhere: drive robot-centric.
        double frameHeading = poseSeeded ? follower.pose().heading() - away : 0;
        DrivePowers powers = ManualDrive.fieldCentric(forward, strafe, turn, frameHeading);
        follower.manual(powers);
        follower.update();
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
