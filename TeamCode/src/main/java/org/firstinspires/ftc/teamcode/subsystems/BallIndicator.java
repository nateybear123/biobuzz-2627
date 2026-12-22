package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.BallSensorConfig;

/**
 * Distance sensor "distance" watches for the 4th ball; lights "light1"/"light2" show GREEN when 4
 * balls are held and PINK otherwise, and a darker shade of each (brake lights) while the robot is slowing down. Any missing device is skipped, so OpModes still run without them.
 */
public final class BallIndicator {
    private final DistanceSensor sensor;
    private final Servo[] lights;
    private final FourBallDetector detector = new FourBallDetector();
    private final BrakeDetector brake = new BrakeDetector();
    private boolean braking;
    private double distanceIn = Double.NaN;
    private double lastLight = Double.NaN;
    /** Fade between the pink and green positions when the ball count changes. */
    private double fadeFrom = Double.NaN, fadeStart = Double.NaN, shown = Double.NaN;
    private boolean lastFull;
    private double maxSlowing;

    public BallIndicator(HardwareMap hardwareMap) {
        sensor = hardwareMap.tryGet(DistanceSensor.class, "distance");
        lights = new Servo[]{hardwareMap.tryGet(Servo.class, "light1"), hardwareMap.tryGet(Servo.class, "light2")};
    }

    /** Call every loop with the robot speed (in/s, NaN = unknown). Returns true when 4 balls are held. */
    public boolean update(double now, double speedInS) {
        braking = BallSensorConfig.BRAKE_LIGHTS && brake.update(now, speedInS, BallSensorConfig.BRAKE_DECEL_IN_S2,
                BallSensorConfig.BRAKE_MIN_SPEED_IN_S, BallSensorConfig.BRAKE_SMOOTH_S, BallSensorConfig.BRAKE_HOLD_S);
        readSensor(now);
        maxSlowing = Math.max(maxSlowing, brake.slowing());
        boolean full = detector.full();
        double target = full ? BallSensorConfig.GREEN_POSITION : BallSensorConfig.PINK_POSITION;
        if (Double.isNaN(shown)) {
            // First loop after PLAY: start at the right color, no fade.
            shown = target;
            lastFull = full;
        }
        if (full != lastFull) {
            fadeFrom = shown;
            fadeStart = now;
            lastFull = full;
        }
        double t = BallSensorConfig.FADE_S > 0 && Double.isFinite(fadeStart)
                ? Math.min(1, (now - fadeStart) / BallSensorConfig.FADE_S) : 1;
        shown = t >= 1 ? target : fadeFrom + (target - fadeFrom) * t;
        boolean fading = t < 1;
        setLights(braking && !fading
                ? (full ? BallSensorConfig.BRAKE_GREEN_POSITION : BallSensorConfig.BRAKE_PINK_POSITION)
                : shown);
        return full;
    }

    public boolean full() { return detector.full(); }
    public boolean hasSensor() { return sensor != null; }
    public double distanceInches() { return distanceIn; }

    /**
     * INIT: both lights fade between light and dark blue, but the sensor is already read, so a robot that starts holding 4 balls
     * (preloaded, or Auto collected and did not shoot them) is green the moment PLAY is pressed.
     */
    public void init(double now) {
        double light = BallSensorConfig.INIT_LIGHT_BLUE_POSITION, dark = BallSensorConfig.INIT_DARK_BLUE_POSITION;
        double period = BallSensorConfig.INIT_FADE_S;
        // 0 = light blue, 1 = dark blue, smooth sine sweep.
        double t = period > 0 ? 0.5 - 0.5 * Math.cos(2 * Math.PI * now / period) : 0;
        init(now, light + (dark - light) * t);
    }

    /** INIT with a status color (light servo position) instead of blue. */
    public void init(double now, double position) {
        readSensor(now);
        setLights(position);
    }

    private void readSensor(double now) {
        if (sensor == null) return;
        distanceIn = sensor.getDistance(DistanceUnit.INCH);
        boolean seen = Double.isFinite(distanceIn) && distanceIn < BallSensorConfig.DETECT_IN;
        detector.update(now, seen, BallSensorConfig.FULL_AFTER_S, BallSensorConfig.EMPTY_AFTER_S);
    }

    /** Lights off (end of OpMode). */
    public void off() { setLights(0); }

    private void setLights(double position) {
        if (position == lastLight) return;
        lastLight = position;
        for (Servo light : lights) if (light != null) light.setPosition(position);
    }

    public String status() {
        String b = String.format(" | slowing %.0f (max %.0f, brake at %.0f)%s", brake.slowing(), maxSlowing,
                BallSensorConfig.BRAKE_DECEL_IN_S2, braking ? " BRAKING" : "");
        if (sensor == null) return "No distance sensor (\"distance\")" + b;
        return String.format("%s | %.1f in%s", detector.full() ? "4 BALLS" : "not full", distanceIn, b);
    }
}
