package org.firstinspires.ftc.teamcode.qualifiers.autonomous;

import org.firstinspires.ftc.teamcode.qualifiers.QualRobot;

import dev.nextftc.robot.opmode.NextAutonomous;

/**
 * Leave only, driving as soon as PLAY is pressed. The path is the visualizer export this file was
 * first made from: red (31.7537, 132.6599) -> (5.7858, 112.0146), heading held at 270; the numbers
 * now live in paths/LeavePaths. Everything else (alliance pick in INIT, stopping at the wall, the
 * pose handed to TeleOp) is shared with "Leave Auto (backup)": see {@link LeaveAutoBase}.
 */
@NextAutonomous(name = "Leave Auto New", group = "Qualifiers", preselectTeleop = "Qual TeleOp")
public class newLeaveAuto extends LeaveAutoBase {
    public newLeaveAuto(QualRobot robot) { super(robot, 0); }
}
