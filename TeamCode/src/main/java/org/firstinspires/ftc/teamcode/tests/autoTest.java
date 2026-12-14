package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Pedro Test Auto", group = "Test")
public class autoTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        Mecanum drivetrain = new Mecanum(
                hardwareMap, Constants.drivetrainConfig);

        PinpointLocalizer localizer = new PinpointLocalizer(
                hardwareMap, Constants.localizerConfig);

        Follower follower = new Follower(
                localizer,
                drivetrain,
                new Foresight(Constants.foresightConfig)
        );

        follower.setPose(Pose.zero());

        com.pedropathing.paths.Path path = line(
                Pose.zero(),
                new Pose(12, 0, 0)
        ).constant(0);

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        follower.setPose(Pose.zero());
        follower.update();
        follower.follow(path);

        resetRuntime();

        try {
            while (opModeIsActive() && getRuntime() < 4) {
                follower.update();

                telemetry.addData("X", follower.pose().x());
                telemetry.addData("Y", follower.pose().y());
                telemetry.addData("Heading",
                        Math.toDegrees(follower.pose().heading()));
                telemetry.addData("Busy", follower.isBusy());
                telemetry.addData("Mode", follower.mode());
                telemetry.update();

                idle();
            }
        } finally {
            drivetrain.stop();
        }
    }
}