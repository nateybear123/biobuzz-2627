package org.firstinspires.ftc.teamcode.qualifiers;

import java.util.Collections;
import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakePulley;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PollenBlocker;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;

// Keep exactly one public NextRobot implementation in TeamCode for auto-discovery.
public class QualRobot implements NextRobot {
    public final Intake intake = new Intake();
    public final Turret turret = new Turret();
    public final Flywheel flywheel = new Flywheel();
    public final FlowerIntakePulley flowerIntakePulley = new FlowerIntakePulley();
    public final PollenBlocker pollenBlocker = new PollenBlocker();

    private final Set<Mechanism> mechanisms = Collections.unmodifiableSet(
            new HashSet<>(Arrays.asList(
                    intake, turret, flywheel, flowerIntakePulley, pollenBlocker
            ))
    );

    public QualRobot() {
        // Hardware is lazy: do not read it during robot discovery at app startup.
    }

    @Override
    public Set<Mechanism> getMechanisms() {
        return mechanisms;
    }

    // Called after NextFTC provides this OpMode's hardwareMap; refresh SDK motor references.
    public void initialize(HardwareMap hardwareMap) {
        intake.initialize(hardwareMap);
        flywheel.initialize(hardwareMap);
        turret.initialize(hardwareMap);
        pollenBlocker.initialize();
        flowerIntakePulley.initialize();
    }

    public void stopAll() {
        intake.stopImmediately();
        turret.shutdown();
        flywheel.stopImmediately();
    }

    @Override
    public void periodic() {
        // TODO: Add robot-wide updates here if needed.
    }
}
