package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Turret - Pinpoint + Limelight", group = "Turret tests")
public final class TurretVisionTest extends TurretAimTest {
    @Override protected boolean useCamera() { return true; }
}
