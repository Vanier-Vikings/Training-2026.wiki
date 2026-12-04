# Swerve Subsystem

> How the robot's swerve drivetrain is set up in code: hardware, configuration files, commands, and what still needs fixing. For programmers working on driving.

## Overview

The `Swerve` subsystem drives the robot. The plan is to describe the drivetrain hardware in [YAGSL](https://docs.yagsl.com) JSON files and build a swerve drive from them. The Java code in `Swerve.java` is written against the YAMS swerve API (`SwerveDriveConfig`, `SwerveDrive`, `SwerveInputStream`), while `RobotContainer.java` uses YAGSL's `SwerveInputStream`. These do not fit together yet; see [Known issues](#known-issues).

| Item | Location |
|---|---|
| Subsystem class | `src/main/java/frc/robot/Subsystems/SwerveSubsystem/Swerve.java` |
| Constants | `src/main/java/frc/robot/Subsystems/SwerveSubsystem/SwerveConstants.java` |
| Hardware config (JSON) | `src/main/deploy/swerve-config/` |
| Used by | `src/main/java/frc/robot/RobotContainer.java` |

Related vendor libraries (from `vendordeps/`):

| Library | Version | Used for |
|---|---|---|
| YAGSL | 2026.4.1 | `swervelib.*` (JSON parser, `SwerveInputStream` in `RobotContainer`) |
| YAMS | 2026.10.13 | Swerve config, drive and telemetry classes used in `Swerve.java` |
| PathplannerLib | 2026.1.2 | `AutoBuilder` in `RobotContainer`; `RobotConfig` imported in `Swerve.java` |
| CTRE Phoenix 6 | 26.3.0 | Kraken X60 drive motors, Pigeon 2 gyro |
| REVLib | 2026.0.5 | SPARK MAX angle motors |
| ThriftyLib | 2026.3.2 | Thrifty absolute encoders (required by YAGSL) |
| ReduxLib | 2026.1.2 | Required by YAGSL |

## Hardware

Taken from `src/main/deploy/swerve-config/`. All devices are on the default CAN bus (`"canbus": ""`).

**Gyro:** Pigeon 2 (`pigeon2_can`), CAN ID 0. Axis `yaw`, not inverted.

| Module | Drive motor (Kraken X60 on TalonFX) | Angle motor (NEO on SPARK MAX) | Absolute encoder | Location (front, left) |
|---|---|---|---|---|
| Front left | CAN 1 | CAN 2 | Thrifty analog, id 0, channel 0 | (11, 11) |
| Front right | CAN 4 | CAN 5 | Thrifty analog, id 0, channel 0 | (11, -11) |
| Back left | CAN 7 | CAN 8 | Thrifty analog, id 0, channel 0 | (-11, 11) |
| Back right | CAN 10 | CAN 11 | Thrifty analog, id 0, channel 0 | (-11, -11) |

In every module, the drive and angle motors are not inverted, the absolute encoder is not inverted, and `absoluteEncoderOffset` is 0. Locations are in inches from the robot centre (YAGSL convention: +front is towards the robot front, +left towards the robot left).

**Physical properties** (`modules/physicalproperties.json`):

| | Gear ratio | Wheel diameter |
|---|---|---|
| Drive | 16.9 : 1 | 4 in |
| Angle | 25 : 1 | — |

**Module PID** (`modules/pidfproperties.json`; `pidfproperties_sim.json` has the same values):

| | P | I | D |
|---|---|---|---|
| Drive | 1 | 0 | 0 |
| Angle | 0.01 | 0 | 0.1 |

## Configuration files

```text
src/main/deploy/swerve-config/
├── swervedrive.json            # gyro and list of modules
└── modules/
    ├── frontleft.json          # one file per module: motors, encoder, inversion, offset, location
    ├── frontright.json
    ├── backleft.json
    ├── backright.json
    ├── physicalproperties.json # gear ratios, wheel diameter
    ├── pidfproperties.json     # module PID (real robot)
    └── pidfproperties_sim.json # module PID (simulation)
```

When you change hardware (a CAN ID, an inverted motor, an encoder offset), edit these JSON files, not the Java code. Each file has a `$schema` line pointing to `https://config.yagsl.com/schemas/...`, so editors such as VS Code can check your edits against that schema.

> The files follow the `config.yagsl.com` schema, which is not the format the installed YAGSL 2026.4.1 parser reads. See [Known issues](#known-issues), item 7.

## Code

### Constructor

`Swerve()` builds a `SwerveDriveConfig`:

- Starting pose: (3 m, 3 m), facing 0°.
- Registers itself as the subsystem (`withSubsystem(this)`).
- Drive-to-pose controllers: translation `PIDController(4, 0, 0)`, rotation `PIDController(3, 0, 0)`. A code comment says live tuning needs both.
- Telemetry: published under `swerve` with `TelemetryVerbosity.HIGH`.

It then calls `SwerveParser.parse(...)` on the deploy folder `swerve/base` and `SwerveParser.createSwerveDrive(cfg)` to create the drive. See [Known issues](#known-issues): that folder doesn't exist and those methods don't exist in YAGSL 2026.4.1.

### Public methods

| Method | Returns | What it does |
|---|---|---|
| `getAngularVelocityStream(x, y, rot)` | `SwerveInputStream` | Builds a drive input stream from three suppliers (translation x, translation y, rotation). |
| `driveFieldRelative(stream)` | `Command` | Runs every loop, driving field-relative with the speeds from the stream. Named "Drive Field Relative". |
| `zeroGyro()` | `Command` | One-shot command that resets the gyro heading. Named "Zero Gyro". Meant to be bound to a button for recovering the heading on the field. |

`periodic()` updates telemetry, and `simulationPeriodic()` steps the simulation.

### SwerveConstants

| Constant | Value | Meaning (from code comments) |
|---|---|---|
| `kPModuleTurningController` | 0.5 | How aggressively a module turns to its target angle. |
| `kPModuleDriveController` | 0 | Starts at 0; raise it when tuning drive response. |
| `kMaxSpeedMetersPerSecond` | 10.0 | Maximum drive speed. |
| `translationController` | `PIDController(4, 0, 0)` | Translation PID. |
| `rotationController` | `PIDController(1, 0, 0)` | Rotation PID. |

> No other code uses `SwerveConstants` yet. `Swerve.java` creates its own controllers, and its rotation P is 3, not 1. The module PID actually loaded comes from the JSON files, not from these constants.

### How RobotContainer uses it

`RobotContainer` creates the subsystem (`m_swerve`) and builds two YAGSL input streams from the Xbox controller on port 0:

- **Angular velocity** (`driveAngularVelocity`, used for the default command): translation from the left stick (`-getLeftX()` as x, `-getLeftY()` as y), turn rate from the right stick X axis, deadband 0.05, `scaleTranslation(8.8)`, alliance-relative control on.
- **Direct angle** (`driveDirectAngle`): a copy of the first stream where the right stick (X and Y) gives the heading to face.

Each stream is passed to `m_swerve.driveFieldOriented(...)`, and `driveFieldOrientedAngularVelocity` is set as the swerve default command. The direct-angle command is created but not used. No button is bound to `zeroGyro()`.

## Known issues

Checked against the main repository at commit `cc68d63` (`Swerve.java` last changed in `5a4b299`, `RobotContainer.java` in `5442e2f`, the JSON files in `ab26f00`) and against the sources of the installed vendor libraries listed above. Several of these stop the code from compiling or the robot from starting. Fix them before trusting this subsystem on the robot.

**Compile errors in `Swerve.java`**

1. **Two classes named `SwerveDrive`.** `Swerve.java` imports both `swervelib.SwerveDrive` (YAGSL) and `yams.commands2.swerve.SwerveDrive`. Keep only one.
2. **YAMS imports use package names that don't exist in YAMS 2026.10.13.** In the installed version the classes are `yams.mechanisms.swerve.SwerveDrive`, `yams.mechanisms.swerve.utility.SwerveInputStream`, `yams.mechanisms.config.SwerveDriveConfig`, `yams.telemetry.SwerveDriveTelemetryConfig` and `yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity`. The code imports them from `yams.commands2.swerve.*` and `yams.core.telemetry.*`.
3. **Missing imports.** `SwerveDriveConfig` isn't imported at all, and the `Filesystem` import is commented out (`org.wpilib.system.Filesystem`). For WPILib 2026 (GradleRIO 2026.2.1) the class is `edu.wpi.first.wpilibj.Filesystem`.
4. **`SwerveParser` calls don't match YAGSL 2026.4.1.** YAGSL has no static `SwerveParser.parse(...)` and no `createSwerveDrive(SwerveDriveConfig)`. Its API is `new SwerveParser(directory).createSwerveDrive(maxSpeed)`, which returns a YAGSL `SwerveDrive`. The rest of `Swerve.java` (`setFieldRelativeChassisSpeeds`, `updateTelemetry`, `simIterate`) uses YAMS `SwerveDrive` methods that YAGSL's `SwerveDrive` does not have.

**Compile errors in `RobotContainer.java`**

5. **Calls to methods that don't exist.** It calls `m_swerve.getSwerveDrive()` and `m_swerve.driveFieldOriented(...)`, but `Swerve` only has `getAngularVelocityStream`, `driveFieldRelative` and `zeroGyro`.
6. **Two kinds of `SwerveInputStream`.** `RobotContainer` uses `swervelib.SwerveInputStream` (YAGSL), but `Swerve` is written for the YAMS `SwerveInputStream`.

**Configuration problems**

7. **JSON files don't match the installed YAGSL parser.** YAGSL 2026.4.1's `SwerveParser`:
   - reads `swervedrive.json`, `controllerproperties.json`, `modules/pidfproperties.json`, `modules/physicalproperties.json` and the module files. `controllerproperties.json` is missing.
   - expects the keys `imu`/`invertedIMU` (not `gyro`/`gyroInvert`), `encoder` in module files (not `absoluteEncoder`), and `conversionFactors` in `physicalproperties.json` (not `gearing`).
   - does not recognise the device types `pigeon2_can` (it uses `pigeon2`), `talonfx_krakenx60` (it uses `krakenx60` or `talonfx`) or `thrifty_analog` (it uses `thrifty`), and throws an error for unknown types.

   Either regenerate the files in the format of the installed YAGSL version, or switch to the library version that the `config.yagsl.com` schema belongs to.

   > TODO: confirm which YAGSL/YAMS version the `config.yagsl.com` schema is meant for.
8. **Wrong deploy path.** The code loads `swerve/base` from the deploy directory, but the JSON files are in `swerve-config/`.
9. **Absolute encoders not set up.** All four modules use the same encoder (id 0, channel 0), and every `absoluteEncoderOffset` is 0. Each module needs its own channel and a measured offset.

**Behaviour problems in `RobotContainer.java`**

10. **Translation axes are probably swapped.** YAGSL's `SwerveInputStream.of(drive, x, y)` takes x as forward and y as left; YAGSL's own example passes `-getLeftY()` as x and `-getLeftX()` as y. This code passes `-getLeftX()` as x and `-getLeftY()` as y, so pushing the stick sideways would drive forward.
11. **Translation scale out of range.** `scaleTranslation(8.8)`: YAGSL documents this value as a factor in (0, 1] that is applied before multiplying by the maximum chassis speed (its example uses 0.8).
12. **Direct-angle stream is incomplete and unused.** `driveDirectAngle` never calls `headingWhile(true)`, which YAGSL's example uses to turn on heading control, and `driveFieldOrientedDirectAngle` is never bound or scheduled.
13. **PathPlanner is never configured.** `RobotContainer` calls `AutoBuilder.buildAutoChooser()`, but nothing calls `AutoBuilder.configure(...)`. PathplannerLib 2026.1.2 throws "AutoBuilder was not configured before attempting to build an auto chooser" in that case, so the robot code would crash at startup.

**Clean-up**

14. **Unused imports and constants.** `Swerve.java` imports `RobotConfig` (PathPlanner) but doesn't use it. `SwerveConstants.java` imports `RadiansPerSecond`, `RotationsPerSecond`, `PIDConstants`, `Pose2d`, `Rotation2d`, `Rotation3d`, `Transform3d` and `Units` without using them, and none of its constants are used anywhere.

## Next steps

- [ ] Choose YAGSL or YAMS for `SwerveDrive` and `SwerveInputStream`, and use the same one in `Swerve.java` and `RobotContainer.java`.
- [ ] Make the JSON config match the chosen library version, and fix the deploy path and imports. Get a clean build.
- [ ] Add a `getSwerveDrive()` method (or change `RobotContainer`) and make the method names match.
- [ ] Check the joystick axis order and the translation scale.
- [ ] Configure PathPlanner's `AutoBuilder` from the swerve subsystem.
- [ ] Wire each absolute encoder to its own channel and measure the offsets.
- [ ] Tune the module PID and the drive-to-pose PID, then move the final values into `SwerveConstants`.
- [ ] Bind `zeroGyro()` to a controller button.

## See also

- [[Home]]
- [YAGSL documentation](https://docs.yagsl.com)
- [YAGSL config generator](https://broncbotz3481.github.io/YAGSL-Example/)
