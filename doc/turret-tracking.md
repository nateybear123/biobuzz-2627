# Turret tracking

The turret aims at the raised CELL of your alliance's HIVE using Pedro/Pinpoint odometry. The Limelight on the turret corrects small odometry and turret-encoder errors, detects when the HIVE tips, and the fused pose gives a distance for the flywheel.

## How it works

- **Odometry aim.** `OdometryAim` turns the robot pose into a turret angle toward the CELL, picking the equivalent angle that stays inside the cable limits.
- **Camera correction.** `CellObservation` uses only tag positions, never the Limelight's Euler angles. The FTC SDK relabels those angles, so they are unreliable. With two or more tags it fits a line through them to find the tag row center exactly. With one tag it assumes the row faces the camera. That is close head-on but can be several inches off at steep angles, so one-tag frames get half weight and are only used right after the CELL was seen raised with two or more tags.
- **Camera off until calibrated.** With `AimConfig.CAMERA_CALIBRATED = false` (the default) the camera only detects HIVE tips and feeds calibration telemetry. It does not move the aim. Set it true after step 9 below. D-pad right is ignored until then; the *Turret - Pinpoint + Limelight* test turns fusion on anyway so you can calibrate.
- **Fusion.** `GoalTracker` compares where the camera saw the tag row with where it should be. The difference is the odometry error at that moment, and a smoothed copy shifts the aim point and distance. It looks up the robot pose at the frame's capture time, ignores frames taken while spinning faster than 90°/s, and needs 3 agreeing frames before accepting a big jump. The correction fades with a 2 s half-life when the camera loses the tags, and it is cleared when the target CELL changes.
- **Tip detection.** The raised CELL's cluster reads right-side up from the robot and the lowered one reads upside-down (FTC AprilTag cluster tech tip). Orientation comes from the left-to-right order of tag IDs in the image. If the selected CELL reads lowered, or the other CELL reads raised, for 0.4 s, the turret switches CELLs. A manual switch blocks auto-switching for 2 s, and an auto switch blocks the next one for 1.5 s.
- **Distance to flywheel.** `ShotTable` interpolates flywheel ticks/s from the fused distance. Odometry alone is accurate enough for distance (a 1 inch error at 100 inches is 1%); the camera mainly sharpens the angle.

## Controls

**Qual TeleOp**, gamepad 1: field-centric drive (stick up drives away from your alliance wall). BACK re-applies the configured start pose when the robot is parked there. A flips the flower pulley down or up.

Gamepad 2:

| When | Button | Action |
| --- | --- | --- |
| INIT | D-pad left / right | RED / BLUE alliance |
| INIT | X | Robot is sitting at its start pose (drops any pose left by AUTO) |
| INIT | START | Home the turret now (before the match only, see below). BACK cancels |
| Any time | Left stick button | Turret is pointing straight forward: hand zero when there is no switch or homing failed |
| Running | Hold right trigger | SHOOT: flywheel spins up; blocker opens and intake feeds once aimed and at speed |
| Running | Hold left trigger | Force the blocker open (override) |
| Running | Right bumper / left bumper | Flywheel on at distance-based speed / off |
| Running | Y | Switch CELL |
| Running | D-pad left / right | Odometry only / odometry + Limelight |
| Running | START | Re-home on the limit switch |
| Running | Right stick X | Manual turret override |
| Running | Hold BACK | Freeze turret |
| Running | A / B / X, D-pad up/down | Intake on / off / reverse, intake speed |

Telemetry shows **READY TO SHOOT** when the turret is within 2° and the flywheel is at speed.

**Pollen blocker.** It closes on PLAY and stays closed until the operator holds the shoot trigger and the robot is ready. Once open it stays open until the trigger is released, so it never snaps shut on a ball mid-shot. Set `ShotGate.RECHECK_BETWEEN_SHOTS = true` to re-close it whenever the flywheel drops below speed between balls. While the blocker is open the intake runs forward at `Intake.FEED_SPEED` to carry balls into the flywheel; when it closes, the intake goes back to whatever the operator had set. Measure `PollenBlocker.OPEN_POSITION` and `CLOSED_POSITION`; they are placeholders.

**When homing is allowed.** Before the match, homing in INIT is legal: R103 lets an OpMode move motors to a set position during INIT, and G304.H only requires the robot to be fully still once initialization is done. The sweep ends and holds still, so press gamepad 2 START in INIT and wait for "Homed" before the match starts. During the AUTO-to-TELEOP transition, G403 forbids any powered movement, so do not press START then. If the turret is still not homed when PLAY is pressed, it homes automatically. Once `HOME_WINDOW_TICKS` is measured, the encoder zero carries over from the previous OpMode when the switch confirms it, so TeleOp skips re-homing after AUTO. Until then, every OpMode homes on PLAY. A re-home with START stays inside the cable limits.

There is no AUTO OpMode yet. When you write one, set `AimConfig.BLUE_ALLIANCE` there and call `PoseStorage.save(follower.pose())` every loop so TeleOp starts from where AUTO ended.

Without a start pose, driving falls back to robot-centric and the turret only takes manual input.

Odometry starts tracking at INIT. If the robot is moved after INIT, press gamepad 2 X to re-seed the start pose.

**Test OpModes:**
- *Turret - Pinpoint* and *Turret - Pinpoint + Limelight* power only the turret; push the chassis by hand.
- *Shot Tuning* drives normally. D-pad up/down changes flywheel speed by 50. START records the distance and speed to telemetry and the robot log.

## Calibration, in order

All values live in `TeamCode/.../turret/AimConfig.java`. Angles a person types end in `_DEG`. Field coordinates are the official FTC frame: origin at field center, +X toward the audience, +Y from the red wall toward blue, heading counterclockwise from +X. `FieldFrame` converts to Pedro.

1. **Pedro.** Set the motor and Pinpoint names in `pedro/Constants.java`. Run the Pinpoint, Mecanum and Foresight tuners and paste in their output.
2. **Start poses.** Set `RED_START_*` and `BLUE_START_*` (FTC inches and degrees). Aiming stays off until they are set.
3. **Turret direction and gearing.** Positive power must turn the turret counterclockwise; set `REVERSE_MOTOR` if not. That flips power and encoder together, so if ticks go down while power is positive, the encoder wiring is wrong and homing will refuse to run. Turn it exactly one revolution and set `TICKS_PER_TURN`; the default assumes a 25:7 reduction.
4. **Limit switch.** Name the REV magnetic switch `turretHome` (digital port). Set `HOME_SEARCH_DIRECTION` toward it and `HOME_SWITCH_ANGLE_DEG` to the turret angle at its center. After the first good home, copy the window width printed in the status into `HOME_WINDOW_TICKS`; that enables the width check, the carried-over-zero check, and optional `REHOME_ON_PASS`.
5. **Cable limits.** Set `MIN_ANGLE_DEG` and `MAX_ANGLE_DEG` with margin. They default to NaN, which keeps the turret still.
6. **Controller.** Tune `KP`, then `KS` until small errors close, then `KV` while spinning the robot in place.
7. **Odometry aim.** Set `PIVOT_FORWARD` and `PIVOT_LEFT`. From two known spots, check that the turret points at both CELLs.
8. **Camera.** Configure the Limelight AprilTag pipeline for 36h11, 3.25 in tags, full 3D. Set `CAMERA_PITCH_DEG`, `CAMERA_YAW_DEG`, `CAMERA_FORWARD` and `CAMERA_LEFT` relative to the turret pivot. The code assumes Limelight OS 2026.x camera axes (X right, Y down, Z forward); OS 2027 changes them.
9. **Field geometry.** In *Turret - Pinpoint + Limelight*, park at a known pose and compare "Seen tag row (FTC)" with "Configured tag row (FTC)". Adjust `CELL_TAG_REACH` and `HIVE_OFFSET_Y` until they match within about 2 inches, then set `CAMERA_CALIBRATED = true`. The defaults come from manual figures, not field measurement. `CELL_AIM_REACH` is where shots should enter; tune it last from real shots.
10. **Starting CELL.** Confirm which CELL is raised at match start and set `RED_START_AUDIENCE_RAISED` / `BLUE_START_AUDIENCE_RAISED`. Tip the HIVE by hand both ways and check the auto switch. If it switches the wrong way, flip `UPRIGHT_MEANS_RAISED`.
11. **Mechanisms.** Measure `PollenBlocker.OPEN_POSITION` / `CLOSED_POSITION`, `FlowerIntakePulley.DOWN_POSITION` / `UP_POSITION` (up must keep the 18-inch starting size), and `Intake.FEED_SPEED`. Confirm the intake and flywheel spin the right way.
12. **Shot table.** Use *Shot Tuning* at 4 to 6 distances and copy the logged points into `ShotTable.POINTS`. The current points are placeholders.

## Known limits

- An absolute encoder on the motor shaft does not give the turret angle through the gearing; it would need to be on the turret axis.
- The kept-over zero assumes the turret hub's encoder count survives between OpModes. A hub brown-out resets it; measuring `HOME_WINDOW_TICKS` lets the switch catch that.
- Shot lead while driving, hood angle, and automatic feeding are not implemented.
- Host tests prove the math, not on-robot accuracy.

## Validation

```
./gradlew :TeamCode:compileDebugJavaWithJavac
./gradlew :TeamCode:testDebugUnitTest
```

## Sources

- [FIRST BIOBUZZ Competition Manual TU06](https://ftc-resources.firstinspires.org/ftc/archive/2027/game/manual): sections 9.5, 9.6, 9.9, 10.3.1 and rule G403.
- [FTC AprilTag cluster tech tip](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html): upright vs upside-down clusters.
- [FTC field coordinate system](https://ftc-docs.firstinspires.org/field-coordinate-system).
- [Limelight JSON results](https://docs.limelightvision.io/docs/docs-limelight/apis/json-results-specification): pose arrays are x, y, z, pitch, yaw, roll.
- FTC SDK 12.0.0 `LLResult.createPose3DRobot` and `AprilTagGameDatabase.getBioBuzzTagLibrary()`; NextFTC `NextLimelight.getPedroPose()` for the Pedro frame.
