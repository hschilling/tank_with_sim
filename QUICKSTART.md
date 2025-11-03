# Quick Start Guide

## What You Got

Complete FRC robot code with:
- ✅ Tank/Arcade drive with **4 SparkMax motors** and **Pigeon2 IMU**
- ✅ Flywheel shooter with **2 SparkMax motors**
- ✅ Full simulation support for both subsystems
- ✅ Modern command factory pattern (WPILib 2024+)
- ✅ Ready to deploy or simulate

## Essential Files (Use These)

### Core Robot Code
1. **DriveSubsystem.java** - Tank drive with Pigeon2 and command factories
2. **ShooterSubsystem.java** - Flywheel shooter with command factories
3. **RobotContainer_Complete.java** - Button bindings and autonomous

### Documentation
4. **INTEGRATION_GUIDE.md** - How everything fits together
5. **UPDATES_SUMMARY.md** - Changes made (Pigeon2 + command factories)
6. **DRIVE_README.md** - Detailed drive setup guide
7. **README.md** - Shooter setup guide
8. **SIMULATION_GUIDE.md** - Quick reference for simulation

### Deprecated Files (Can Delete)
- ❌ TankDriveCommand.java - No longer needed (using command factories now)
- ❌ ArcadeDriveCommand.java - No longer needed (using command factories now)
- ❌ RunShooter.java - No longer needed (using command factories now)
- ❌ RobotContainer.java (the old one) - Use RobotContainer_Complete.java instead

## 5-Minute Setup

### Step 1: Install Vendor Libraries

Open WPILib VSCode and install these vendor libraries:

**REVLib** (for SparkMax):
```
https://software-metadata.revrobotics.com/REVLib-2025.json
```

**CTRE Phoenix 6** (for Pigeon2):
```
https://maven.ctr-electronics.com/release/com/ctre/phoenix6/latest/Phoenix6-frc2025-latest.json
```

*How to install:* WPILib Menu → Manage Vendor Libraries → Install new library (online)

### Step 2: Configure Your CAN IDs

Edit `DriveSubsystem.java` (around line 54):
```java
private static final int LEFT_LEADER_ID = 1;      // Your left leader SparkMax
private static final int LEFT_FOLLOWER_ID = 2;    // Your left follower SparkMax
private static final int RIGHT_LEADER_ID = 3;     // Your right leader SparkMax
private static final int RIGHT_FOLLOWER_ID = 4;   // Your right follower SparkMax
private static final int PIGEON_ID = 9;           // Your Pigeon2 IMU
```

Edit `ShooterSubsystem.java` (around line 28):
```java
private static final int SHOOTER_MOTOR_ID = 10;   // Your shooter leader SparkMax
private static final int FOLLOWER_MOTOR_ID = 11;  // Your shooter follower SparkMax
```

### Step 3: Configure Physical Constants

Edit `DriveSubsystem.java` (around line 58):
```java
// Measure your robot!
private static final double WHEEL_DIAMETER_METERS = Units.inchesToMeters(6.0);
private static final double GEAR_RATIO = 10.71;  // Check your gearbox
private static final double TRACK_WIDTH_METERS = Units.inchesToMeters(26.0);
```

### Step 4: Copy Files to Your Project

```
YourProject/src/main/java/frc/robot/
├── RobotContainer.java           ← Copy from RobotContainer_Complete.java
└── subsystems/
    ├── DriveSubsystem.java       ← Copy this file
    └── ShooterSubsystem.java     ← Copy this file
```

### Step 5: Test!

**In Simulation:**
```bash
./gradlew simulateJava
```

**On Real Robot:**
```bash
./gradlew deploy
```

## Button Layout

### Driver Controller (Port 0)
- **Left Stick Y** → Left side (tank) / Forward (arcade)
- **Right Stick Y** → Right side (tank) / Turn (arcade)
- **Back** → Reset gyro to 0°
- **Start** → Reset position to (0, 0)

### Operator Controller (Port 1)
- **Right Trigger** → Shooter 100%
- **Left Trigger** → Shooter 50%
- **A Button** → Shooter 75%

## Switch Between Tank and Arcade

In `RobotContainer_Complete.java`, comment/uncomment in `configureDefaultCommands()`:

```java
// Tank Drive (default)
m_drive.setDefaultCommand(
    m_drive.tankDriveCommand(
        () -> -m_driverController.getLeftY(),
        () -> -m_driverController.getRightY()
    )
);

// Arcade Drive (uncomment to use)
// m_drive.setDefaultCommand(
//     m_drive.arcadeDriveCommand(
//         () -> -m_driverController.getLeftY(),
//         () -> -m_driverController.getRightX()
//     )
// );
```

## Simulation Features

When you run simulation:

1. **Field2d Widget**: Shows robot position - add "Field" from NetworkTables
2. **Realistic Physics**: Motors, encoders, and gyro all simulated
3. **Current Draw**: See simulated current consumption
4. **Odometry**: Track where your robot thinks it is

## What's Different From Old Code

### 1. Command Factories Instead of Command Files

**Old way:**
```java
new TankDriveCommand(m_drive, () -> left, () -> right)
```

**New way (2024+ recommended):**
```java
m_drive.tankDriveCommand(() -> left, () -> right)
```

Commands are created from the subsystem - no separate files needed!

### 2. Pigeon2 Instead of ADXRS450

**Benefits:**
- More accurate
- Easier to configure (Phoenix Tuner X)
- Built into simulation
- Better CAN communication

### 3. Full Simulation Support

Both subsystems work perfectly in simulation:
- Drive: Uses `DifferentialDrivetrainSim`
- Shooter: Uses `FlywheelSim`
- Gyro: Uses `Pigeon2SimState`

## Troubleshooting

### "CAN device not found"
→ Check CAN IDs match your robot hardware

### "Vendor library not found"
→ Install REVLib and Phoenix 6 vendor libraries

### "Robot doesn't move in sim"
→ Open Simulation GUI and enable robot
→ Check that voltages are being applied (SmartDashboard)

### "Wrong drive direction"
→ Check motor inversion in DriveSubsystem
→ Try flipping joystick negation (remove the `-`)

## Next Steps

1. **Test drive** on practice bot
2. **Tune physical constants** to match simulation
3. **Add closed-loop control** (PID for velocity)
4. **Create autonomous routines** using PathPlanner
5. **Add more mechanisms** using the same patterns

## Need Help?

1. **INTEGRATION_GUIDE.md** - Complete walkthrough
2. **UPDATES_SUMMARY.md** - What changed from basic example
3. **Chief Delphi** - FRC community forums
4. **WPILib Docs** - https://docs.wpilib.org

## Quick Reference: Command Factories Available

### DriveSubsystem
- `tankDriveCommand(left, right)` - Tank drive control
- `arcadeDriveCommand(speed, rotation)` - Arcade drive control
- `stopCommand()` - Stop driving
- `resetGyroCommand()` - Reset gyro to 0
- `resetOdometryCommand(pose)` - Reset position

### ShooterSubsystem
- `runShooterCommand(speed)` - Run shooter at speed
- `stopShooterCommand()` - Stop shooter

All commands automatically require their subsystem and handle initialization/cleanup!

---

**You're all set! Deploy and drive! 🤖**
