# Swerve Subsystem

> How the robot's swerve drivetrain is set up in code: hardware, configuration files, commands, and what still needs fixing. For programmers working on driving.

## Overview

The `Swerve` subsystem drives the robot. It uses [YAGSL](https://docs.yagsl.com) to read the drivetrain hardware from JSON files and build a `SwerveDrive`. It also uses YAMS classes for telemetry and drive input streams.

| Item | Location |
|---|---|
| Subsystem class | `src/main/java/frc/robot/subsystems/SwerveSubsystem/Swerve.java` |
| Constants | `src/main/java/frc/robot/subsystems/SwerveSubsystem/SwerveConstants.java` |
| Hardware config (JSON) | `src/main/deploy/swerve-config/` |
| Used by | `src/main/java/frc/robot/RobotContainer.java` |

Vendor libraries: `yagsl-2026.4.1`, `yams`, `PathplannerLib-2026.1.2`, `Phoenix6-26.3.0`, `REVLib`, `ThriftyLib-2026`.

## Hardware

Taken from `src/main/deploy/swerve-config/`.

**Gyro:** Pigeon 2 on CAN ID 0 (default CAN bus). It reads yaw and is not inverted.

| Module | Drive motor (Kraken X60, TalonFX) | Angle motor (NEO, SPARK MAX) | Absolute encoder | Location (front, left) in inches |
|---|---|---|---|---|
| Front left | CAN 1 | CAN 2 | Thrifty analog, channel 0 | (11, 11) |
| Front right | CAN 4 | CAN 5 | Thrifty analog, channel 0 | (11, -11) |
| Back left | CAN 7 | CAN 8 | Thrifty analog, channel 0 | (-11, 11) |
| Back right | CAN 10 | CAN 11 | Thrifty analog, channel 0 | (-11, -11) |

**Physical properties** (`modules/physicalproperties.json`):

| | Gear ratio | Wheel diameter |
|---|---|---|
| Drive | 16.9 : 1 | 4 in |
| Angle | 25 : 1 | — |

**Module PID** (`modules/pidfproperties.json`; the `_sim` file has the same values):

| | P | I | D |
|---|---|---|---|
| Drive | 1 | 0 | 0 |
| Angle | 0.01 | 0 | 0.1 |

## Configuration files

```
src/main/deploy/swerve-config/
├── swervedrive.json            # gyro and list of modules
└── modules/
    ├── frontleft.json          # one file per module: motors, encoder, offset, location
    ├── frontright.json
    ├── backleft.json
    ├── backright.json
    ├── physicalproperties.json # gear ratios, wheel diameter
    ├── pidfproperties.json     # module PID (real robot)
    └── pidfproperties_sim.json # module PID (simulation)
```

When you change hardware (a CAN ID, an inverted motor, an encoder offset), edit these JSON files, not the Java code. The `$schema` line in each file links to YAGSL's schema, so VS Code can check your edits.

## Code

### Constructor

`Swerve()` builds a drive config:

- Starting pose: (3 m, 3 m), facing 0°.
- Drive-to-pose controllers: translation `PIDController(4, 0, 0)`, rotation `PIDController(3, 0, 0)`. Live tuning needs these.
- Telemetry: published under `swerve` with `TelemetryVerbosity.HIGH`.

It then parses the deploy folder `swerve/base` and creates the `SwerveDrive`. See [Known issues](#known-issues): that folder doesn't exist.

### Public methods

| Method | Returns | What it does |
|---|---|---|
| `getAngularVelocityStream(x, y, rot)` | `SwerveInputStream` | Builds a drive input stream from three joystick suppliers. |
| `driveFieldRelative(stream)` | `Command` | Runs continuously, driving field-relative from the stream. Named "Drive Field Relative". |
| `zeroGyro()` | `Command` | One-shot command that resets the gyro heading. Bind it to a button for when the heading drifts during a match. |

`periodic()` updates telemetry, and `simulationPeriodic()` steps the simulation.

### SwerveConstants

| Constant | Value | Meaning |
|---|---|---|
| `kPModuleTurningController` | 0.5 | How aggressively a module turns to its target angle. |
| `kPModuleDriveController` | 0 | Start at 0 and raise it when tuning drive response. |
| `kMaxSpeedMetersPerSecond` | 10.0 | Maximum drive speed. |
| `translationController` | `PIDController(4, 0, 0)` | Translation PID. |
| `rotationController` | `PIDController(1, 0, 0)` | Rotation PID. |

> No other code uses `SwerveConstants` yet. `Swerve.java` sets its own controllers, and its rotation P is 3, not 1.

### How RobotContainer uses it

`RobotContainer` creates the subsystem and builds two joystick input streams from the Xbox controller on port 0:

- **Angular velocity** (the default command): the left stick translates, and the right stick X axis sets the turn rate. It uses a 0.05 deadband and multiplies translation by 8.8. Controls are alliance-relative.
- **Direct angle:** a copy of the first stream where the right stick sets the heading to face.

## Known issues

The code as committed (`5a4b299 update swerve`) has the following problems. Several of them probably stop it from compiling. Fix them before trusting this subsystem on the robot.

1. **Two classes named `SwerveDrive`.** `Swerve.java` imports both `swervelib.SwerveDrive` and `yams.commands2.swerve.SwerveDrive`. Keep only one.
2. **Missing imports.** `SwerveDriveConfig` isn't imported, and the `Filesystem` import is commented out (`org.wpilib.system.Filesystem`). WPILib's class is `edu.wpi.first.wpilibj.Filesystem`.
3. **Wrong deploy path.** The code loads `swerve/base`, but the JSON files are in `swerve-config/`.
4. **RobotContainer calls methods that don't exist.** It calls `m_swerve.getSwerveDrive()` and `m_swerve.driveFieldOriented(...)`, but `Swerve` only has `getAngularVelocityStream` and `driveFieldRelative`.
5. **Two kinds of `SwerveInputStream`.** `RobotContainer` uses `swervelib.SwerveInputStream`, but `Swerve` uses `yams.commands2.swerve.SwerveInputStream`.
6. **Package name capitalization.** The folder is `subsystems`, but the package is `frc.robot.Subsystems...`. This works on Windows but fails on case-sensitive systems such as GitHub Actions on Linux.
7. **Absolute encoders not set up.** All four modules use analog channel 0, and every `absoluteEncoderOffset` is 0. Each module needs its own channel and a measured offset.
8. **Unused imports and constants.** `RobotConfig` (PathPlanner) is imported but not used, and the PID values in `SwerveConstants` don't match `Swerve.java`.

## Next steps

- [ ] Choose YAGSL or YAMS for `SwerveDrive` and `SwerveInputStream`, and use the same one in both files.
- [ ] Fix the deploy path and imports, and get a clean build.
- [ ] Wire each absolute encoder to its own channel and measure the offsets.
- [ ] Tune the module PID and the drive-to-pose PID, then move the final values into `SwerveConstants`.
- [ ] Bind `zeroGyro()` to a controller button.

## See also

- [[Home]]
- [YAGSL documentation](https://docs.yagsl.com)
- [YAGSL config generator](https://broncbotz3481.github.io/YAGSL-Example/)
