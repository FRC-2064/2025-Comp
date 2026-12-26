# Leviathon — FRC Team 2064 (2025 REEFSCAPE)

Competition robot code for **Leviathon**, built by **FRC Team 2064 (The Panther Project)** for the 2025 *FIRST* Robotics Competition game, **REEFSCAPE**.

- **Website:** [2064.team/robots](https://2064.team/robots)
- **Tech Binder:** [2025 Tech Binder](https://docs.google.com/document/d/1K1W7tFvQORxGdeVYFVmcui_Rp_pjpnrxnWppQKtIbKc/edit?usp=sharing)
- **CAD:** [Onshape Assembly](https://cad.onshape.com/documents/84aab1f5e8a8ef064d51cd97/w/bfd42c11acc702220d21d6f0/e/5c837614b45c5f4d0d116b19?renderMode=0&uiState=6a0b56dc1e28e318c6da23ca)

> **Season Highlights:** Waterbury District Finalist, New England District Championship Qualifier, and 2025 Connecticut Top 10 finisher.

---

## Architecture Overview

The robot uses WPILib's command-based framework with a **YAGSL** swerve drivetrain, **triple-Limelight MegaTag 2** vision pose fusion, **PathPlanner** autonomous routines and on-the-fly pathfinding, and a NetworkTables **Control Board** integration for reef/level/feeder/cage target selection.

```text
src/main/java/frc/robot/
├── Main.java
├── Robot.java                       # Lifecycle hooks, PathPlanner warmup, Limelight throttling
├── RobotContainer.java              # Subsystems, NamedCommands, AutoChooser, Xbox bindings
├── commands/
│   ├── BasicCommands.java           # Arm, end-effector, and climb command factories
│   └── FeederIntakeCommand.java     # Sensor-terminated feeder coral intake
├── subsystems/
│   ├── RobotSubsystem.java          # Superstructure state machine (OTF pathing + arm/wrist/EE)
│   ├── arm/
│   │   ├── ArmSubsystem.java        # Dual-Kraken X60 arm with fused CANcoder + Motion Magic
│   │   ├── WristSubsystem.java      # Kraken wrist with fused CANcoder + Motion Magic
│   │   ├── EndEffectorSubsystem.java# 3x SparkMAX roller intake/outtake + CANrange coral sensor
│   │   └── ClimbSubsystem.java      # Closed-loop SparkMAX cage clamp + SparkFlex endgame winch
│   ├── drive/
│   │   └── SwerveSubsystem.java     # YAGSL swerve + 3x Limelight MegaTag 2 + OTF pathfinding
│   └── leds/
│       └── LEDSubsystem.java        # CTRE CANdle status/climb animations
└── utils/
    ├── Constants.java               # CAN IDs, setpoints, camera transforms, field poses
    ├── Enums.java                   # Subsystem & superstructure state enums
    ├── LimelightHelpers.java        # Limelight NT4 / MegaTag 2 helper library
    └── controlboard/
        ├── AutoPoster.java          # Publishes available PathPlanner autos to Control Board
        ├── ControlBoardHelpers.java # NetworkTables interface for operator Control Board
        ├── ReefLookup.java          # Reef face (A–L) coral & algae pose lookup maps
        ├── RobotConfigProvider.java # Resolves Control Board target into poses & setpoints
        └── RobotConfiguration.java  # Immutable target configuration record
```

---

## Hardware & CAN Map

| Subsystem | Hardware | CAN ID(s) | Notes |
| --- | --- | --- | --- |
| **Drivetrain** | 4x REV SparkFlex (NEO Vortex) drive + angle, 4x CANcoder, Pigeon 2 | FL: `18`/`17`/`4`, FR: `16`/`15`/`3`, BL: `14`/`13`/`2`, BR: `12`/`11`/`5`, IMU: `60` | Configured via YAGSL JSON in `src/main/deploy/swerve/` |
| **Arm** | 2x CTRE Kraken X60 (TalonFX) + CANcoder | Leader `27`, Follower `26`, Encoder `25` | 225:1 reduction, fused CANcoder, Motion Magic + cosine gravity |
| **Wrist** | 1x CTRE Kraken (TalonFX) + CANcoder | Motor `47`, Encoder `48` | Fused CANcoder, Motion Magic + cosine gravity |
| **End Effector** | 3x REV SparkMAX + CTRE CANrange | Top `30`, Left `28`, Right `29`, CANrange `55` | Auto-stops feeder intake when CANrange detects coral |
| **Climber** | 1x REV SparkMAX (clamp) + 1x REV SparkFlex (winch) | Clamp `21`, Winch `48` | Absolute-encoder clamp PID; winch gated to endgame (`<= 30 s`) |
| **Vision** | 3x Limelight (`limelight-one`, `limelight-two`, `limelight-three`) | NetworkTables | MegaTag 2 pose fusion; throttled to `800` while disabled |
| **LEDs** | CTRE CANdle | `59` | 8×64 matrix rainbow animation on climb |

---

## Driver Controls (Xbox Controller — Port 0)

Target reef face (`A–L`), reef level (`Algae`, `L1`, `L2`, `L3`), feeder side, and cage slot are selected on Team 2064's custom NetworkTables **Control Board**.

| Input | Action |
| --- | --- |
| **Left Stick / Right Stick X** | Field-oriented swerve drive (moving sticks immediately cancels OTF pathfinding) |
| **Right Trigger (hold)** | Run end-effector intake for active Control Board configuration |
| **Left Trigger (hold)** | Run end-effector outtake for active Control Board configuration |
| **A** | On-the-fly pathfind + score at active Control Board target |
| **B** | On-the-fly pathfind to selected coral feeder station |
| **Y** | Move arm/wrist directly to active Control Board scoring preset (triggers climb sequence when set to Cage) |
| **X** | Move arm/wrist to front feeder intake preset |
| **D-Pad Up / Down** | Arm to Climb Up preset / Arm to Back L2 preset |
| **D-Pad Left** | Toggle climber cage clamp open/closed |
| **D-Pad Right (hold)** | Winch in climber (active during endgame) |
| **Start** | Zero drivetrain gyro |
| **Back** | Toggle arm and wrist neutral mode (Brake / Coast) |

---

## Autonomous Routines

PathPlanner autos live in `src/main/deploy/pathplanner/autos/` and are selectable from SmartDashboard (`Auto Chooser`):

- `E2 EF E3 F3 F2`
- `J2 I2 A2 B2 (Back)`
- `J2 I2 A2 B2 (Front)`
- `J2 IJA J3 I3 I2`
- `Left Front`
- `Middle H3`
- `Right Front`

---

## Building & Simulation

Requires **WPILib 2025** (Java 17):

```bash
# Build robot code and run checks
./gradlew build

# Launch desktop robot simulation
./gradlew simulateJava
```

> **Archival Note:** This repository is a cleaned, read-only release of Leviathon's 2025 competition codebase. Original tuned hardware constants and PathPlanner competition autos are preserved; dead code, unused paths, and clear logic bugs (such as missing switch `break`s and wrist setpoint units) have been cleaned up for readability.
