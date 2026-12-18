# FRC 2026 robot code: how Claude works in this repo

WPILib 2026 Java, command-based (Commands v2), Phoenix 6 (Pro licensed), PathPlanner, Limelight.
The robot is described in `docs/robot-spec.md`. Read it first. Never invent hardware values that are not in it; leave a named constant with `// TODO(hardware): ...`.

## Workflow: Opus plans, Sonnet executes

1. **Plan (Opus, the main session).** Read the spec and the existing code. Write a short numbered plan of small tasks, each naming the files it touches and how it will be checked. Show the plan to the human and wait for approval.
2. **Execute (Sonnet).** Hand each task to the `frc-executor` subagent (`.claude/agents/frc-executor.md`), one task at a time, with the exact spec section and file paths.
3. **Check.** After each task: `./gradlew build` must pass. For mechanism changes, also run `./gradlew simulateJava` long enough to see it start without exceptions. Errors go back to the executor with the full message.
4. **Review (Opus).** Read the diff against the spec and the rules below before accepting. Then the human tests in the simulator.

## Rules for robot code

- **Docs first.** Before writing code for an API, check the official docs and follow them:
  - Commands v2: https://docs.wpilib.org/en/stable/docs/software/commandbased/index.html
  - Phoenix 6: https://v6.docs.ctr-electronics.com/en/stable/ and the API reference at https://api.ctr-electronics.com/phoenix6/stable/java/
  - Limelight: https://docs.limelightvision.io/docs/docs-limelight/getting-started/summary (MegaTag2 for localization; `LimelightHelpers.java` is in this repo)
  - PathPlanner: https://pathplanner.dev/home.html
- **Every sensor is accounted for.** For each sensor in the spec, the code must: read it, publish it to the dashboard/telemetry, and use it where the spec says. List sensors you touched in your summary.
- Command-based structure: subsystems own hardware and expose **command factory methods** (`public Command intake()`); bindings live in `RobotContainer`; no hardware access from commands outside the subsystem.
- Use WPILib units or SI (meters, seconds, volts). Use `SensorToMechanismRatio` so Phoenix positions are in mechanism units.
- All tunable numbers live in a `Constants` nested class for that subsystem, with units in the name (e.g. `kIntakePositionMeters`).
- Apply TalonFX configs once in the constructor with retries; set current limits and neutral mode on every motor.
- Every mechanism gets simulation support (`TalonFXSimState` + a WPILib physics sim) so it can be tested without hardware.
- Do not edit `src/main/java/frc/robot/generated/TunerConstants.java` except for values in the spec.
