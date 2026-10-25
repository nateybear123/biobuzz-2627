package org.firstinspires.ftc.teamcode.turret;

/**
 * Converts between the official FTC field frame and Pedro Pathing's frame.
 *
 * FTC: origin at field center, +X toward the audience, +Y from red toward blue.
 * Pedro: origin in a field corner, 0 to 144 inches. The relation used here is
 * pedro = translate(72, 72) * rotate(+90 degrees) * ftc, the same one NextFTC's
 * {@code NextLimelight.getPedroPose()} uses. Any rigid transform works as long as start poses,
 * goals and autonomous paths all go through this one class.
 */
public final class FieldFrame {
    private FieldFrame() { }

    public static final double HALF_FIELD = 72.0;

    public static double pedroX(double ftcX, double ftcY) { return HALF_FIELD - ftcY; }
    public static double pedroY(double ftcX, double ftcY) { return HALF_FIELD + ftcX; }
    public static double pedroHeading(double ftcHeading) { return ftcHeading + Math.PI / 2; }

    public static double ftcX(double pedroX, double pedroY) { return pedroY - HALF_FIELD; }
    public static double ftcY(double pedroX, double pedroY) { return HALF_FIELD - pedroX; }
    public static double ftcHeading(double pedroHeading) {
        return OdometryAim.wrap(pedroHeading - Math.PI / 2);
    }
}
