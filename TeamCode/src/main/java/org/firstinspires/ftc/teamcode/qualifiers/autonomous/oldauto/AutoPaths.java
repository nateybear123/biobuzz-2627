package org.firstinspires.ftc.teamcode.qualifiers.autonomous.oldauto;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/**
 * Autonomous paths, exported from the Pedro visualizer for RED (red wall at x = 0, audience at
 * y = 0, same frame as {@link org.firstinspires.ftc.teamcode.turret.FieldFrame}). BLUE uses the
 * same numbers mirrored across the field's center line x = 72.
 *
 * To change a path: edit it in the visualizer for red and copy the new numbers into
 * {@link #pose} calls here, keeping the {@code pose(...)} wrapper so blue stays mirrored.
 */
public final class AutoPaths {
    private final boolean blue;

    public final Pose start, shootPreloads, gardenIntake, shootGardenBalls, flower1Intake,
            shootFlowerBalls, flower2Intake, shootFlower2Balls, park;

    public AutoPaths(boolean blue) {
        this.blue = blue;
        start = pose(56, 8, 90);
        shootPreloads = pose(45, 22, 270);
        gardenIntake = pose(10, 9, 270);
        shootGardenBalls = pose(45, 22, 270);
        flower1Intake = pose(11, 48, 180);
        shootFlowerBalls = pose(48, 115, 90);
        flower2Intake = pose(48, 130, 90);
        shootFlower2Balls = pose(48, 118, 90);
        park = pose(10, 108, 90);
    }

    /** Red visualizer pose (inches, degrees) to this alliance's Pedro pose. */
    private Pose pose(double x, double y, double headingDeg) {
        if (blue) {
            x = 144 - x;
            headingDeg = 180 - headingDeg;
        }
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    /** Control points only use x and y. */
    private Pose point(double x, double y) { return pose(x, y, 0); }

    /** Heading only, for interpolator segments. */
    private Pose heading(double headingDeg) { return pose(0, 0, headingDeg); }

    public Path shootPreloads() {
        return Paths.line(start, shootPreloads).constant(shootPreloads);
    }

    public Path gardenIntake() {
        return Paths.curve(shootPreloads, point(9.9473, 26.261), point(8.8608, 31.1435), gardenIntake)
                .constant(gardenIntake);
    }

    public Path shootGardenBalls() {
        return Paths.line(gardenIntake, shootGardenBalls).constant(shootGardenBalls);
    }

    public Path flower1Intake() {
        return Paths.curve(shootGardenBalls, point(21.4662, 40.6072), point(41.1833, 48.8536), flower1Intake)
                .heading(Interpolator.piecewise()
                        .until(0.4, Interpolator.linear(heading(270), heading(180)))
                        .until(1, Interpolator.constant(heading(180))));
    }

    public Path shootFlowerBalls() {
        return Paths.curve(flower1Intake, point(25.8894, 45.894), point(30.2625, 79.1494),
                        point(7.9163, 96.8337), shootFlowerBalls)
                .heading(Interpolator.piecewise()
                        .until(0.1629, Interpolator.constant(heading(180)))
                        .until(0.6787, Interpolator.linear(heading(180), heading(90)))
                        .until(1, Interpolator.constant(heading(90))));
    }

    public Path flower2Intake() {
        return Paths.line(shootFlowerBalls, flower2Intake).constant(flower2Intake);
    }

    public Path shootFlower2Balls() {
        return Paths.line(flower2Intake, shootFlower2Balls).constant(shootFlower2Balls);
    }

    /** Park from wherever the robot is (the routine may cut over to it early). */
    public Path park(Pose from) {
        return Paths.line(from, park).constant(park);
    }
}
