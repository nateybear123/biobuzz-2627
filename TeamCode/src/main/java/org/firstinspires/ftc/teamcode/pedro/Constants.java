package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;

/**
 * Pedro Pathing 3 setup. Every value below is a PLACEHOLDER until you run the tuners
 * (Pinpoint, Mecanum, then Foresight) and paste in the code they print.
 *
 * TeleOp only uses manual driving, which needs correct motor names/directions and Pinpoint
 * offsets/directions. The Foresight values only matter for following paths and holding position.
 */
public class Constants {


    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.4535019041046384);
        c.yPodOffset.set(-6.945203045221764);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.7206667483267304);
                Controller secondaryTranslationalForward = Controller.proportional(0.26626710693655825);
                Controller primaryTranslationalLateral = Controller.proportional(0.8263925005025169);
                Controller secondaryTranslationalLateral = Controller.proportional(0.30532994732138363);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016656103876185373));
                c.brake.set(Controller.proportionalFeedforward(0.014157688294757567));

                c.headingFeedback.set(Controller.proportional(7.5));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.054468863351869776, 0.007440570148179143));

                c.linearBrakeCoefficients.set(Matrix.diag(0.04794986184308672, 0.04652178706779505));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002434836265894468, 0.002248358285494724));

                c.maxAchievableForwardVelocity.set(61.42140722270604);
                c.maxAchievableStrafeVelocity.set(48.4435942515518);
                c.naturalForwardDeceleration.set(62.417229374800165);
                c.naturalStrafeDeceleration.set(98.61997980582937);

            }
    );

    public static Localizer localizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    public static Drivetrain drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static Follower create(HardwareMap hardwareMap) {
        // Pedro 3 order: localizer, drivetrain, algorithm.
        return new Follower(localizer(hardwareMap), drivetrain(hardwareMap), new Foresight(foresightConfig));
    }

}
