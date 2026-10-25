package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Turret - Pinpoint", group = "Turret tests")
public final class TurretOdometryTest extends TurretAimTest {
    @Override protected boolean useCamera() { return false; }
}
