package org.firstinspires.ftc.teamcode.qualifiers.autonomous.oldauto;

import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;

import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Red Auto", group = "Qualifiers", preselectTeleop = "Qual TeleOp")
public class RedAuto extends QualAuto {
    public RedAuto(QualRobot robot) { super(robot, false); }
}
