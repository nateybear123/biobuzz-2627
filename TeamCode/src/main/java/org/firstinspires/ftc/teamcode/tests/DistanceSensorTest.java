package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Reads the distance sensor named "distance" (any sensor the SDK exposes as a DistanceSensor, e.g.
 * the REV 2m Distance Sensor or a REV Color Sensor V3) and shows it. Nothing moves.
 */
@TeleOp(name = "Distance Sensor Test", group = "Tests")
public class DistanceSensorTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        DistanceSensor sensor = hardwareMap.tryGet(DistanceSensor.class, "distance");
        telemetry.addData("distance", sensor != null ? "Found - press PLAY" : "NOT FOUND in Robot Configuration");
        telemetry.update();
        waitForStart();
        if (sensor == null) return;

        double min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY;
        while (opModeIsActive()) {
            double in = sensor.getDistance(DistanceUnit.INCH);
            boolean valid = Double.isFinite(in) && in < 300; // Out of range reads very large.
            if (gamepad1.a) { min = Double.POSITIVE_INFINITY; max = Double.NEGATIVE_INFINITY; }
            if (valid) { min = Math.min(min, in); max = Math.max(max, in); }
            telemetry.addData("Distance (in)", valid ? String.format("%.2f", in) : "out of range");
            telemetry.addData("Distance (cm)", valid ? String.format("%.1f", sensor.getDistance(DistanceUnit.CM)) : "-");
            telemetry.addData("Min / max (in)", Double.isFinite(min)
                    ? String.format("%.2f / %.2f", min, max) : "-");
            telemetry.addData("Sensor", sensor.getDeviceName());
            telemetry.addLine("A resets min/max");
            telemetry.update();
            sleep(50);
        }
    }
}
