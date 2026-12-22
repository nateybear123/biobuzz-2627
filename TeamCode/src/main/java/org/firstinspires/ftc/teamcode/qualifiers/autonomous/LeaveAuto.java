package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;

import dev.nextftc.robot.opmode.NextAutonomous;

/** Leave only, after waiting 25 s on the start pose so the partner's auto has the field. See {@link LeaveAutoBase}. */
@NextAutonomous(name = "Leave Auto (backup)", group = "Qualifiers", preselectTeleop = "Qual TeleOp")
public class LeaveAuto extends LeaveAutoBase {
    public LeaveAuto(QualRobot robot) { super(robot, 25.0); }
}
