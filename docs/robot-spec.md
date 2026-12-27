# Robot spec: FRC 2026 REBUILT

This is the single source of truth for what the robot is. The planner (Opus) reads it before planning; the executor (Sonnet) implements from it. Update it whenever the hardware changes.

Values marked **TBD** are not decided yet. Code must keep them as clearly named constants with a `TODO(hardware)` comment.

## Robot-wide

| Item | Value |
|---|---|
| Game | FRC 2026 REBUILT (game piece: FUEL) |
| Frame | 30 in long (front-back) x 24 in wide, rectangular |
| Bumpers | 91 cm long x 78 cm wide (team measured 2026-12-20) |
| Height | 30 in: **taller than the 22.25 in TRENCH clearance, so the robot can never drive through a TRENCH** (autos cross the BUMPs) |
| Mass | 65 kg (team estimate) |
| Drivetrain | Swerve, SDS MK4i, L2 ratio (6.746:1 drive, 150/7 steer, couple 50/14), 4 in wheels |
| Drive + steer motors | Kraken X60 (TalonFX), Phoenix Pro licensed |
| Module encoders | CANcoder on each module |
| Gyro | Pigeon 2.0, CAN ID 0, on the `swerve` CANivore. Mounted flat and upside down, printed X to the back, Y to the left: mount pose yaw 180° + roll 180° (TODO(hardware): confirm yaw increases counter-clockwise) |
| Vision | Limelight 3G, network name `limelight-gg` (team wrote "limelight gg"; hostnames can't contain spaces), mount: 9 cm behind center (toward shooter), centered, 70 cm up, no tilt; facing the shooter (yaw 180°) |
| CAN buses | Swerve (8 TalonFX, 4 CANcoders, Pigeon): CANivore `swerve` (from Tuner X). Intake, indexer, kicker, shooter: CANivore `subsystems` (team, 2026-12-20) |
| Theoretical top speed | ~4.73 m/s at 12 V (measure on the real robot) |
| Driver controller | PS5 controller on port 0 (the user names buttons R1/L1) |
| Team number | 3211 |

### CAN ID map

Real IDs from the team's workshop sheet and Tuner X (2026-12-20), still grouped by system: drivetrain 0-8 (CANivore `swerve`), intake 50s, indexer 25, kicker 35, shooter 40s (CANivore `subsystems`).
CTRE IDs are unique **per device type**, so a TalonFX and a CANcoder may share a number.

| ID | Device |
|---|---|
| 2 / 1, CANcoder 1 | Front-left drive / steer (drive 2, steer 1) |
| 3 / 4, CANcoder 2 | Front-right drive / steer |
| 5 / 6, CANcoder 3 | Back-left drive / steer |
| 7 / 8, CANcoder 4 | Back-right drive / steer |
| 0 | Pigeon 2 |
| 50 | Intake roller (leader) |
| 51 | Intake roller (follower, opposed to 50) |
| 55 | Intake extension |
| 25 | Indexer belt floor |
| 35 | Kicker |
| 40 | Shooter flywheel, gearbox A, leader |
| 41 | Shooter flywheel, gearbox A (follows 40, aligned) |
| 42 | Shooter flywheel, gearbox B (follows 40, opposed) |
| 43 | Shooter flywheel, gearbox B (follows 40, opposed) |

Swerve values come from the team's Tuner X project (2026-12-20), then fixed on the robot (2026-12-21): drive sides flipped (drove backward), steer inverts and CANcoder direction flipped with offsets negated (steering was mirrored). The generated file had wheel radius 0, speed 0 and module positions ±4.6875/±6.1875 in; the code keeps 2 in, 4.73 m/s and ±12.375/±9.375 in (confirmed by the team) until Tuner X is regenerated.

### roboRIO DIO map

| DIO | Device |
|---|---|
| 5 | Intake extension "fully stowed" limit switch. **Reads true when pressed** (team measured) |

## Neutral (brake/coast) modes

| Mechanism | Mode | Why |
|---|---|---|
| Swerve drive + steer | Brake | stops quickly, resists pushing |
| Intake extension | Brake | holds position on the slope |
| Intake rollers | Coast | just spin down |
| Indexer | Brake | holds balls on the belt |
| Kicker | Brake | stops fast so a staged ball doesn't enter the shooter |
| Shooter flywheels | Coast | heavy flywheel spins down on its own; braking stresses gearboxes |

## Mechanism: Intake

**Job:** pick up FUEL from the floor. Rollers on a rack-and-pinion extension that slides out of the frame.

### Rollers
- Motors: 2x Kraken X60, CAN 50 (leader) and 51 (follower, `MotorAlignmentValue.Opposed`).
- Roller: 42 mm diameter, 30:14 reduction motor to roller (14t -> 30t).
- Requirement: roller surface speed = **2x robot top speed** (~9.46 m/s).
- **Hardware problem:** at 30:14 the max surface speed is ~6.2 m/s (Kraken ~100 rps free). 2x robot speed needs a reduction of 1.39:1 or less. The code clamps the target to what the motor can reach.
- Control: velocity closed loop (`VelocityVoltage` with FOC), units = roller surface m/s via `SensorToMechanismRatio`.
- Current limits: stator 60 A, supply 40 A. Neutral mode: coast.

### Extension
- Motor: 1x Kraken X60, CAN 55. Reduction to the pinion 11.67:1 (MAXPlanetary 5:1, then 18t -> 42t).
- Pinion: 36 teeth, 10 DP (same shaft as the 42t) -> 3.6 in pitch diameter -> 0.2873 m per pinion turn -> 0.0246 m per motor turn.
- Travel: 0.335 m between hard stops. Positions: stowed = 0.00 m, intake = 0.325 m.
- **Temporary (2026-12-22): the limit switch doesn't work**, so `Intake.Constants.kStowedSwitchInstalled = false`: close the intake before the code starts; soft limit at 0, no homing, motor holds it closed while enabled. It does not hold by itself when disabled.
- Soft limit forward 0.33 m. Reverse is limited by the limit switch (no soft reverse limit).
- Sensors: Kraken integrated encoder; REV limit switch at 0 m wired to roboRIO DIO (normally open). Kraken X60 has no limit-switch port, so the code feeds the switch into `withLimitReverseMotion(...)` and resets position to 0 whenever the switch is pressed.
- Mounted on a **downward slope**: gravity pulls it outward. Use a constant gravity feedforward (`GravityTypeValue.Elevator_Static`, kG negative, tune it). Slope angle **TBD** (needed for better sim).
- Control: Motion Magic position (`MotionMagicVoltage` with FOC), units = meters via `SensorToMechanismRatio`.
- Current limit: stator 60 A. Neutral mode: brake.
- Homing: assume stowed at boot (position 0). When stowing, after reaching ~0 m, if the switch is not pressed, creep inward at low voltage until it is.

### Behavior
| Input | Action |
|---|---|
| Hold R1 | Extend to 0.325 m. Rollers start **intaking** once the extension passes mid-travel (0.1625 m). |
| Hold L1 | Extend to 0.325 m. Rollers start **reversed (dump)** once past mid-travel. |
| Release | Retract to 0 m. Rollers keep their current direction until the extension passes mid-travel inward, then stop. |
| R1 and L1 together | R1 wins (intake). |

- Game-piece sensor: none yet.
- Where FUEL goes after the intake: **TBD** (next mechanism).

## Mechanism: Indexer

**Job:** a belt floor that carries FUEL from the intake/hopper to the kicker.

- Motor: 1x Kraken X60 (TalonFX), CAN 25. Gear ratio 6.67:1 (5:1, then 18t -> 24t pulley). Sensor: built-in encoder only.
- Gravity: none (only the weight of the balls on the belt).
- Control: open-loop voltage (`VoltageOut`), speeds as a fraction of 12 V:
  - **Feed:** 25% (3 V), tuned on the robot so the shooter recovers between FUEL.
  - **Intake-assist (low):** 15% (1.8 V), lowered from 30%.
  - **Dump (reverse):** -15% (-1.8 V) while the intake is dumping (L1).
- Positive output = belt moves FUEL toward the kicker. TODO(hardware): verify direction.
- Neutral mode: brake. Current limit: stator 40 A (placeholder).
- Driver buttons: **none**. Behavior is automatic:
  - While the intake is **intaking** (R1 held, rollers running inward): indexer runs at low speed.
  - While the intake is **dumping** (L1 held, rollers running outward): indexer runs backward at low speed, and the kicker runs backward at 2 m/s (TODO tune) to help eject.
  - **Feed** only when the shooter reports it is at speed. The shooter does not exist yet, so the code exposes a `feed()` command and a "shooter ready" condition that the shooter will provide later; until then feeding never happens.
  - Otherwise: stopped.
- Telemetry: applied voltage, belt velocity (motor rps / 6.67), current, state (STOPPED / INTAKE_ASSIST / DUMPING / FEEDING).
- Simulation: `DCMotorSim` (Kraken X60, 6.67:1, small inertia).

## Mechanism: Kicker

**Job:** feeds FUEL from the indexer into the shooter at high speed.

- Motor: 1x Kraken X60 (TalonFX), CAN **35**. Gear ratio 2:1 (18t -> 36t). Sensor: built-in encoder only.
- Wheels: 2 in diameter. Control: velocity closed loop (`VelocityVoltage` with FOC) in wheel surface speed (m/s). **Target = 80% of the shooter's current target surface speed**, only while the shooter is at its target speed; otherwise stopped.
- Positive output = into the shooter. Motor direction is Clockwise_Positive (reversed after testing on the robot, 2026-12-22).
- Hardware limit: at 2:1 the kicker tops out at about 8 m/s surface speed; 80% of the shooter is about 8 m/s already at 2500 rpm. **When the target is above ~90% of the max, the kicker just runs at full speed (12 V)** (user rule, 2026-12-18), with a one-time driver-station warning. A faster ratio (e.g. 1:1, about 16 m/s) is needed to keep up.
- Runs together with the indexer's feed (both use the same "shooter ready" condition). The shooter doesn't exist yet, so the condition is a placeholder that is always false.
- Positive output = FUEL goes into the shooter. TODO(hardware): verify direction.
- Neutral mode: **brake** (stops fast so a staged ball doesn't roll into the shooter). Current limit: stator 60 A, supply 40 A (placeholders).
- Driver buttons: none.
- Telemetry: applied volts, target surface speed (m/s), surface speed (m/s), stator current, state (STOPPED / FEEDING).
- Simulation: `DCMotorSim` (Kraken X60, 2:1, small inertia).

## Mechanism: Shooter

**Job:** launch FUEL into the HUB. Flywheel only: no hood, no turret.

- Motors: 4x Kraken X60 (TalonFX) in 2 gearboxes, CAN 40-43. Gearbox A = 40 (leader) + 41 (follower, aligned). Gearbox B = 42 + 43 (followers, **opposed**: that gearbox is mounted inverted). TODO(hardware): motor type assumed Kraken X60; verify directions.
- Gear ratio motor:wheel 0.85:1 (40t motor -> 34t, then 18:18 pulley), so wheels turn 1.18x motor speed. Shooter wheel 3 in diameter. Backspin: 1 in sushi wheels geared off the same gearbox (30 -> 20, assumed 1.5x the shooter shaft).
- Sensor: built-in encoders (leader velocity).
- Control: velocity closed loop on the leader (`VelocityVoltage` with FOC), in flywheel RPM/RPS. Coast mode. Current limits: stator 80 A, supply 50 A (placeholders).
- **Target speed from distance to the HUB:** distance = robot pose (odometry + vision) to the alliance HUB center. Lookup table (interpolated), placeholder values to tune on the real robot:
  - 1.5 m -> 2500 rpm, 2.5 m -> 2650 rpm (measured), 3.5 m -> 2950 rpm (measured), 4.5 m -> 3700 rpm, 5.5 m -> 4100 rpm (clamped outside the table).
- **At speed** = within 3% of the target (minimum 50 rpm) for 0.1 s (debounced).
- Driver: **hold R2** to spin up to the distance-based speed.
- **Idle (no R2):** while the robot is inside our ALLIANCE ZONE (within 158.6 in / 4.03 m of our alliance wall, per the game manual), the shooter pre-spins at **2000 rpm** (placeholder) so R2 doesn't start from 0 and cause a current spike. Outside the zone: stopped (coast). User request 2026-12-18.
- "At speed": within 3% (min 50 rpm) for 0.1 s to start feeding; once feeding, stays ready within 15% (min 300 rpm) so FUEL and speed ripple don't make the kicker and indexer stutter.
- Tuning: a number typed into `Tuning/Shooter RPM` (Elastic "Tuning" tab) replaces the table speed while above 0 (max 6000, ignored on FMS, resets to 0 when robot code restarts). Copy the good values into the table.
- The same tab has `Tuning/Kicker RPM` (roller rpm, above ~2700 runs full speed) and `Tuning/Indexer Percent` (feed power), with the same rules: 0 = normal, ignored on FMS.
- **Feeding is automatic:** while R2 is held and the shooter is at speed, the indexer feeds (25%) and the kicker runs at full speed (this is the "shooter ready" condition both of them were waiting for).
- Telemetry: target rpm, measured rpm, distance to HUB, at-speed, leader stator current, state (IDLE / SPINNING_UP / READY); "At speed"/READY only matter while R2 is held, since feeding requires R2.
- Simulation: `FlywheelSim` (4x Kraken X60, 0.85:1, inertia from a 3 in wheel stack, TODO guess).

## Vision: Limelight 3G

- Network name: `limelight-gg`. Localization: **MegaTag2** (`botpose_orb_wpiblue`), fused into the CTRE swerve pose estimator.
- Camera mount (measured by the team, 2026-12-21), in `Vision.Constants`; the code sends it to the Limelight:
  - forward **-0.09 m** (behind center, toward the shooter), side **0.00 m**, up **0.70 m** from robot center on the floor
  - roll **0°**, pitch **0°**, yaw **180°** (faces the shooter)
- Every loop: send the robot yaw (from the drivetrain pose, which comes from the Pigeon 2) with `SetRobotOrientation`.
- Reject a measurement when: no estimate / 0 tags; robot spinning faster than 360°/s (Limelight docs guidance); average tag distance > 5 m (tunable); pose outside the field.
- Std devs: x/y 0.7 m (docs default), heading 9999999 (trust the Pigeon, not vision).
- Field layout: WPILib `AprilTagFields.k2026RebuiltWelded`. Upload the matching `.fmap` to the Limelight.
- In simulation there is no Limelight, so vision simply reports "no target". Driving and auto-aim still work from odometry.

## Driver aid: auto-aim at the HUB

- Hold **L2**: robot keeps driving with the left stick, but its heading is locked so the robot **back** points at the alliance HUB center (the shooter shoots out the back).
- HUB centers come from the AprilTag layout: blue HUB = average of tags 18-21 and 24-27, red HUB = average of tags 2-5 and 8-11 (2026 welded layout, about x=4.63 m / x=11.92 m, y=4.03 m).
- Alliance from the Driver Station; default blue if unknown.
- Publish: aiming active, target heading, heading error, distance to HUB.

## Autonomous (PathPlanner)

- PathPlanner robot settings (`src/main/deploy/pathplanner/settings.json`) match the robot: bumper size 0.91 x 0.78 m (team measured), mass 65 kg (user estimate), MOI 6 (estimate), MK4i L2 gearing 6.746, 2 in wheel radius, module positions ±0.314 m / ±0.238 m, Kraken X60 FOC, max 4.5 m/s.
- Named commands (registered **before** the auto chooser is built):
  - `IntakeOn`: run the intake (extend + rollers in, indexer assists). Runs until interrupted; use it in an event zone or a deadline group.
  - `SpinUp`: spin the shooter to the distance-based speed. Runs until interrupted (use in an event zone while driving to the shot).
  - `AimAndShoot`: stop translating, lock the robot's back on the HUB, spin up for the distance, and feed (indexer + kicker) only once the shooter is at speed AND the heading error is under 3°. Ends after 2.5 s of feeding (TODO tune; no ball sensor yet) or a 5 s timeout.
- The robot is 30 in tall and cannot pass under a TRENCH (22.25 in). Autos that go to the NEUTRAL ZONE cross a BUMP instead: square to it (heading 0° or 180°), at most 2 m/s (TODO tune), intake stowed. `AutoFilesTest` fails any path that puts a robot corner in a TRENCH lane, crosses a BUMP turned, or crosses it faster than 2 m/s.
- Auto chooser on SmartDashboard "Auto Mode" (default: do nothing). Shown on the Elastic Robot Status tab.
