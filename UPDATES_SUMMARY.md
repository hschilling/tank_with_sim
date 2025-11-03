# Updates Summary - Pigeon2 and Command Factory Pattern

## Changes Made

### 1. Replaced ADXRS450 Gyro with CTRE Pigeon2 IMU

**Why**: You mentioned your robot uses a Pigeon2 as the IMU/gyro.

**What Changed**:
- Import `com.ctre.phoenix6.hardware.Pigeon2` instead of `ADXRS450_Gyro`
- Import `com.ctre.phoenix6.sim.Pigeon2SimState` for simulation
- Added `PIGEON_ID` constant (default: 9)
- Updated all gyro-related methods to use Pigeon2 API
- Simulation now uses `m_pigeonSim.setRawYaw()` instead of `m_gyroSim.setAngle()`

**Key Differences**:
```java
// Old (ADXRS450)
m_gyro = new ADXRS450_Gyro();
Rotation2d.fromDegrees(-m_gyro.getAngle());  // Had to negate

// New (Pigeon2)
m_pigeon = new Pigeon2(PIGEON_ID);
m_pigeon.getRotation2d();  // Returns Rotation2d directly, no negation needed
```

### 2. Implemented Command Factory Pattern

**Why**: This is the modern WPILib recommended approach as of 2024. It reduces boilerplate and makes code more maintainable.

**What Changed**:
- Removed separate `TankDriveCommand.java` and `ArcadeDriveCommand.java` files
- Added command factory methods directly to `DriveSubsystem.java`:
  - `tankDriveCommand()`
  - `arcadeDriveCommand()`
  - `stopCommand()`
  - `resetGyroCommand()`
  - `resetOdometryCommand()`
- Updated `RobotContainer` to use factory methods

**Benefits**:
- ✅ Less code to maintain (no separate command files)
- ✅ Commands stay with their subsystem
- ✅ Follows WPILib 2024+ best practices
- ✅ Easier to add new commands
- ✅ Better encapsulation

**Usage Comparison**:
```java
// Old way (separate command class)
m_drive.setDefaultCommand(
    new TankDriveCommand(
        m_drive,
        () -> -m_driverController.getLeftY(),
        () -> -m_driverController.getRightY()
    )
);

// New way (command factory)
m_drive.setDefaultCommand(
    m_drive.tankDriveCommand(
        () -> -m_driverController.getLeftY(),
        () -> -m_driverController.getRightY()
    )
);
```

**Command Factory Implementation**:
```java
// In DriveSubsystem.java
public Command tankDriveCommand(DoubleSupplier leftSpeed, DoubleSupplier rightSpeed) {
    return run(() -> tankDrive(leftSpeed.getAsDouble(), rightSpeed.getAsDouble()))
        .withName("TankDrive");
}
```

The `run()` method is inherited from `SubsystemBase` and automatically:
- Requires this subsystem
- Runs continuously until interrupted
- Provides command composition capabilities

## Files to Use

### Keep These Files:
- ✅ **DriveSubsystem.java** - Updated with Pigeon2 and command factories
- ✅ **RobotContainer_Complete.java** - Updated to use command factories
- ✅ **ShooterSubsystem.java** - No changes needed
- ✅ **RunShooter.java** - Still a separate command (consider converting to factory later)

### Remove These Files (no longer needed):
- ❌ **TankDriveCommand.java** - Replaced by command factory
- ❌ **ArcadeDriveCommand.java** - Replaced by command factory

## Required Vendor Libraries

Make sure you have these installed:

1. **REVLib** (for SparkMax):
   ```
   https://software-metadata.revrobotics.com/REVLib-2025.json
   ```

2. **CTRE Phoenix 6** (for Pigeon2):
   ```
   https://maven.ctr-electronics.com/release/com/ctre/phoenix6/latest/Phoenix6-frc2025-latest.json
   ```

Install via: WPILib → Manage Vendor Libraries → Install new library (online)

## Testing Checklist

### On Real Hardware:
- [ ] Verify Pigeon2 CAN ID matches your robot (default: 9)
- [ ] Test that gyro reads correct heading
- [ ] Verify tank/arcade drive works as expected
- [ ] Check that encoder values are in meters (not rotations)

### In Simulation:
- [ ] Robot position updates on Field2d widget
- [ ] Gyro heading changes when driving in circles
- [ ] Encoder values increase when driving forward
- [ ] Current draw shows realistic values

## Additional Notes

### Pigeon2 Advantages:
- More accurate than older gyros
- Built-in temperature compensation
- Support for pitch/roll if needed
- Better CAN communication
- Easier to configure via Phoenix Tuner X

### Command Factory Advantages:
- Follows WPILib best practices (2024+)
- Less boilerplate code
- Commands defined where they're used
- Easy to create inline commands
- Better IDE autocomplete support

### Migration Tips:
If you have existing commands, you can gradually migrate them:
1. Keep existing command classes working
2. Add factory methods to subsystem
3. Update RobotContainer to use factories
4. Remove old command classes when confident

## Further Reading

- [WPILib Command Factory Docs](https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html#creating-commands-from-subsystems)
- [CTRE Pigeon2 Docs](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/pigeon2.html)
- [Phoenix 6 Simulation](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html)
