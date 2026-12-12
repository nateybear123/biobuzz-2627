package org.firstinspires.ftc.teamcode.turret;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.config.VisionConfig;

/**
 * Camera-only bench test: the turret turns to centre whatever AprilTags the Limelight sees. No
 * Pinpoint or chassis needed. This checks the Limelight connection, the pipeline, the tag
 * detections and that the turret turns the right way for the camera. It is NOT the match aiming
 * code, which corrects the odometry pose with the camera ("Turret - Pinpoint + Limelight").
 *
 * Needs: "turret" motor, a turret zero (absolute encoder "turretAbs", or BACK = pointing forward),
 * "limelight" running an AprilTag pipeline (VisionConfig.PIPELINE, 36h11 family).
 *
 * gamepad1: A track on/off, right stick X manual (leaves tracking), BACK set forward zero, B stop.
 */
@TeleOp(name = "Turret Limelight Bench", group = "Turret tests")
public final class TurretLimelightBench extends OpMode {
    /** Stop chasing this long after the last frame with a tag; the turret holds its last target. */
    private static final double LOST_S = 0.5;

    private TurretAxis axis;
    private Limelight3A camera;
    private boolean track, lastA, lastBack;
    private double target = Double.NaN, lastStamp = Double.NaN, lastSeen = Double.NEGATIVE_INFINITY;
    private double tx = Double.NaN, range = Double.NaN;
    private int tagCount;
    private String ids = "", note = "No frame yet", detail = "-";

    private static double now() { return System.nanoTime() / 1e9; }

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        axis = new TurretAxis(hardwareMap);
        camera = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (camera != null) {
            camera.pipelineSwitch(VisionConfig.PIPELINE);
            camera.setPollRateHz(100);
            camera.start();
        }
    }

    @Override
    public void init_loop() {
        if (gamepad1.back && !lastBack) axis.confirmForwardZero();
        lastBack = gamepad1.back;
        axis.stop();
        readCamera(now());
        status();
        telemetry.addLine("Press PLAY, then A to track. BACK = turret is pointing forward.");
        telemetry.update();
    }

    @Override
    public void loop() {
        double now = now();
        if (gamepad1.back && !lastBack) { track = false; axis.confirmForwardZero(); }
        lastBack = gamepad1.back;
        if (gamepad1.a && !lastA) {
            track = !track;
            target = Double.NaN;
        }
        lastA = gamepad1.a;
        double stick = Math.abs(gamepad1.right_stick_x) > 0.05 ? -gamepad1.right_stick_x : 0;
        if (stick != 0) track = false;

        // A new frame with tags moves the target: tx is positive to the right, which is clockwise.
        if (readCamera(now) && axis.homed()) {
            target = axis.angle() - Math.toRadians(tx) + Math.toRadians(VisionConfig.CAMERA_YAW_DEG);
        }

        if (gamepad1.b) {
            track = false;
            axis.stop();
        } else if (track && Double.isFinite(target)) {
            axis.aim(target, 0);
        } else if (track) {
            axis.stop(); // Tracking, but no tag seen yet.
        } else {
            axis.manual(stick * TurretConfig.MANUAL_POWER);
        }

        telemetry.addData("Mode", gamepad1.b ? "STOPPED" : !track ? "MANUAL (right stick)"
                : now - lastSeen <= LOST_S ? "TRACKING" : Double.isFinite(target) ? "TRACK: tag lost, holding" : "TRACK: waiting for a tag");
        status();
        telemetry.addData("turret actual (deg)", "%.1f", axis.homed() ? Math.toDegrees(axis.angle()) : Double.NaN);
        telemetry.addData("turret target (deg)", "%.1f", track ? Math.toDegrees(target) : Double.NaN);
        telemetry.addData("turret power", "%.3f", axis.power());
        telemetry.addLine("A track on/off | right stick manual | BACK zero | B stop");
        telemetry.update();
    }

    /** True when a new frame containing at least one tag arrived; fills tx, range, ids. */
    private boolean readCamera(double now) {
        if (camera == null) { note = "Limelight not found: name it 'limelight'"; return false; }
        LLResult result = camera.getLatestResult();
        if (result == null) { note = "No result from the Limelight (connected? started?)"; return false; }
        if (result.getPipelineIndex() != VisionConfig.PIPELINE) { note = "Wrong pipeline " + result.getPipelineIndex(); return false; }
        if (result.getStaleness() > VisionConfig.MAX_FRAME_AGE_MS) { note = "Frames are stale (" + result.getStaleness() + " ms)"; return false; }
        double stamp = result.getTimestamp();
        if (stamp == lastStamp) return false; // Same frame as last loop.
        lastStamp = stamp;
        // Diagnostics for "the web page sees tags but this does not".
        detail = String.format("valid %s | type %s | fiducials %d | tx %.1f | age %d ms", result.isValid(),
                result.getPipelineType(), result.getFiducialResults().size(), result.getTx(), result.getStaleness());
        if (result.getFiducialResults().isEmpty()) {
            tagCount = 0;
            note = "Camera running, no AprilTag in view";
            return false;
        }
        double sumTx = 0, sumRange = 0;
        int ranged = 0;
        StringBuilder seen = new StringBuilder();
        for (FiducialResult tag : result.getFiducialResults()) {
            sumTx += tag.getTargetXDegrees();
            seen.append(tag.getFiducialId()).append(' ');
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose != null) {
                sumRange += pose.getPosition().toUnit(DistanceUnit.INCH).z;
                ranged++;
            }
        }
        tagCount = result.getFiducialResults().size();
        tx = sumTx / tagCount;
        range = ranged > 0 ? sumRange / ranged : Double.NaN;
        ids = seen.toString().trim();
        lastSeen = now;
        note = "Seeing " + tagCount + " tag(s)";
        return Double.isFinite(tx);
    }

    private void status() {
        telemetry.addData("Turret", axis.status());
        telemetry.addData("Homed / calibrated", "%s / %s", axis.homed(), TurretConfig.calibrated());
        telemetry.addData("Limelight", note);
        telemetry.addData("Limelight frame", detail);
        telemetry.addData("tag IDs", tagCount > 0 ? ids : "-");
        telemetry.addData("tx (deg, + = tag is to the right)", "%.1f", tagCount > 0 ? tx : Double.NaN);
        telemetry.addData("tag distance (in)", "%.1f", tagCount > 0 ? range : Double.NaN);
    }

    @Override
    public void stop() {
        if (axis != null) axis.stop();
        if (camera != null) camera.stop();
    }
}
