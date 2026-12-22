package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;

import dev.nextftc.robot.opmode.NextTeleop;

/**
 * Shot Tuning for the FAR CELL line only (ShooterConfig.REGRESSION_*). Same controls and steps as
 * {@link ShotTuning}. It starts aimed at the FAR CELL, START records a point only while the FAR
 * CELL is targeted, and D-pad right always applies the fit to the FAR line, so the AUDIENCE line
 * cannot be overwritten from here.
 *
 * The FAR CELL must be the raised one to score: tip the HIVE first. Scoring tips it back, and with
 * the camera on the turret then switches to the AUDIENCE CELL; tip the HIVE again and press Y.
 */
@NextTeleop(name = "Shot Tuning Far", group = "Turret tests")
public class ShotTuningFar extends ShotTuning {
    public ShotTuningFar(QualRobot robot) { super(robot); }

    @Override
    protected boolean farOnly() { return true; }
}
