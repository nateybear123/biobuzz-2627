package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Drive motor check: powers each drive motor on its own so you can see which one does not move.
 * No Pedro, no NextFTC, no direction reversing: every motor runs in its raw FORWARD direction.
 *
 * Gamepad1 (hold): X = front left, Y = front right, A = back left, B = back right,
 * right bumper = all four. Power is 0.5, or the left stick Y if it is pushed.
 *
 * Telemetry shows each motor's hub/port, commanded power, encoder ticks and current draw.
 * Current above about 0.3 A while the wheel does not turn means the motor gets power but is
 * jammed or disconnected mechanically; about 0 A means no power reaches it (wiring/port/config).
 */
@TeleOp(name = "Drive Motor Test", group = "Tests")
public class DriveMotorTest extends OpMode {
    private static final String[] NAMES = {"frontLeft", "frontRight", "backLeft", "backRight"};
    private static final String[] BUTTONS = {"X", "Y", "A", "B"};
    private final DcMotorEx[] motors = new DcMotorEx[4];

    @Override public void init() {
        for (int i = 0; i < 4; i++) {
            motors[i] = hardwareMap.tryGet(DcMotorEx.class, NAMES[i]);
            if (motors[i] == null) continue;
            motors[i].setDirection(DcMotorSimple.Direction.FORWARD);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motors[i].setPower(0);
        }
    }

    @Override public void init_loop() {
        for (int i = 0; i < 4; i++) {
            telemetry.addData(NAMES[i], motors[i] == null ? "NOT FOUND in Robot Configuration"
                    : motors[i].getConnectionInfo());
        }
    }

    @Override public void loop() {
        double stick = -gamepad1.left_stick_y;
        double power = Math.abs(stick) > 0.1 ? stick : 0.5;
        boolean all = gamepad1.right_bumper;
        boolean[] held = {gamepad1.x, gamepad1.y, gamepad1.a, gamepad1.b};

        telemetry.addData("Power", "%.2f (left stick Y to change)", power);
        for (int i = 0; i < 4; i++) {
            String label = NAMES[i] + " [" + BUTTONS[i] + "]";
            if (motors[i] == null) {
                telemetry.addData(label, "NOT FOUND in Robot Configuration");
                continue;
            }
            double p = all || held[i] ? power : 0;
            motors[i].setPower(p);
            telemetry.addData(label, "%s | power %.2f | ticks %d | %.2f A",
                    motors[i].getConnectionInfo(), p,
                    motors[i].getCurrentPosition(), motors[i].getCurrent(CurrentUnit.AMPS));
        }
        telemetry.addData("Controls", "Hold X/Y/A/B for one motor, right bumper for all");
    }

    @Override public void stop() {
        for (DcMotorEx m : motors) if (m != null) m.setPower(0);
    }
}
