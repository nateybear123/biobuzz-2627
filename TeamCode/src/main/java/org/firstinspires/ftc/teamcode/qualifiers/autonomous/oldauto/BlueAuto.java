package org.firstinspires.ftc.teamcode.qualifiers.autonomous.oldauto;

import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;

import dev.nextftc.robot.opmode.NextAutonomous;

/** The red paths mirrored across the field (see AutoPaths). */
@NextAutonomous(name = "Blue Auto", group = "Qualifiers", preselectTeleop = "Qual TeleOp")
public class BlueAuto extends QualAuto {
    public BlueAuto(QualRobot robot) { super(robot, true); }
}
