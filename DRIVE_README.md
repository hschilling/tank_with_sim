# FRC Tank Drive with REVLib Simulation

Complete tank drive implementation using REVLib SparkMax controllers with full WPILib simulation support using `DifferentialDrivetrainSim`.

## Features

- ✅ Tank drive and arcade drive support
- ✅ 4 motor configuration (2 per side with followers)
- ✅ Full simulation with physics model
- ✅ Odometry and field visualization
- ✅ CTRE Pigeon2 IMU integration
- ✅ Encoder position and velocity tracking
- ✅ Command factory pattern (modern WPILib approach)
- ✅ Both teleop and autonomous examples

## Files Included

1. **DriveSubsystem.java** - Main drivetrain subsystem with simulation and command factories
2. **RobotContainer_Complete.java** - Example setup with both drive and shooter using command factories

**Note:** TankDriveCommand and ArcadeDriveCommand are no longer separate files. Commands are now created using the command factory pattern built into DriveSubsystem, which is the recommended WPILib approach as of 2024.

## How Tank Drive Simulation Works

The `DifferentialDrivetrainSim` class models the physics of a differential drivetrain, including:
- Motor dynamics (torque, current draw)
- Wheel slip and friction
- Robot mass and moment of inertia
- Gear ratios

### The Simulation Loop:

```java
// 1. Get motor outputs from SparkMax
double leftVolts = m_leftLeader.getAppliedOutput() * 12.0;
double rightVolts = m_rightLeader.getAppliedOutput() * 12.0;

// 2. Feed voltages to simulation
m_driveSim.setInputs(leftVolts, rightVolts);

// 3. Update physics (20ms timestep)
m_driveSim.update(0.020);

// 4. Read simulated values
double leftPos = m_driveSim.getLeftPositionMeters();
double rightPos = m_driveSim.getRightPositionMeters();
Rotation2d heading = m_driveSim.getHeading();
```

## Command Factory Pattern

This code uses the **command factory pattern**, which is the modern WPILib recommended approach for creating commands. Instead of separate command classes, the subsystem provides factory methods:

```java
// In DriveSubsystem.java
public Command tankDriveCommand(DoubleSupplier leftSpeed, DoubleSupplier rightSpeed) {
    return run(() -> tankDrive(leftSpeed.getAsDouble(), rightSpeed.getAsDouble()))
        .withName("TankDrive");
}

public Command arcadeDriveCommand(DoubleSupplier xSpeed, DoubleSupplier zRotation) {
    return run(() -> arcadeDrive(xSpeed.getAsDouble(), zRotation.getAsDouble()))
        .withName("ArcadeDrive");
}
```

Benefits of command factories:
- ✅ Less boilerplate code (no separate command files needed)
- ✅ Commands are tightly coupled to subsystems
- ✅ Easier to maintain and update
- ✅ Recommended by WPILib team since 2024
- ✅ Better encapsulation of subsystem logic

Usage in RobotContainer:
```java
// Set default command using factory method
m_drive.setDefaultCommand(
    m_drive.tankDriveCommand(
        () -> -m_driverController.getLeftY(),
        () -> -m_driverController.getRightY()
    )
);

// Use in button bindings
m_driverController.back().onTrue(m_drive.resetGyroCommand());
```

## Configuration Guide

### Motor IDs
Update these in `DriveSubsystem.java`:
```java
private static final int LEFT_LEADER_ID = 1;
private static final int LEFT_FOLLOWER_ID = 2;
private static final int RIGHT_LEADER_ID = 3;
private static final int RIGHT_FOLLOWER_ID = 4;
private static final int PIGEON_ID = 9; // CAN ID for Pigeon2 IMU
```

### Physical Constants
Adjust these for your robot:
```java
// Wheel diameter (6 inch wheels)
private static final double WHEEL_DIAMETER_METERS = Units.inchesToMeters(6.0);

// Gear ratio (10.71:1 standard SS gearbox)
private static final double GEAR_RATIO = 10.71;

// Track width (26 inches between wheels)
private static final double TRACK_WIDTH_METERS = Units.inchesToMeters(26.0);

// Robot mass
private static final double ROBOT_MASS_KG = 60; // kg

// Moment of inertia (affects turning)
private static final double ROBOT_MOI = 7.5; // kg*m^2
```

### Finding Your Robot's MOI
The moment of inertia affects how quickly your robot turns. To estimate:

1. **Use CAD**: Most CAD software can calculate MOI
2. **Rough estimate**: `MOI ≈ mass * (trackWidth/2)²`
   - For a 60kg robot with 26" track width: `MOI ≈ 60 * 0.165² ≈ 1.6 kg*m²`
3. **Tune empirically**: If sim turns faster/slower than real robot, adjust MOI

## Important Simulation Features

### Encoder Conversion Factors
The code automatically converts encoder readings to meters:
```java
// Motor rotations → wheel rotations → meters
POSITION_CONVERSION = (π * diameter) / gearRatio
VELOCITY_CONVERSION = POSITION_CONVERSION / 60  // RPM to m/s
```

### Pigeon2 IMU Simulation
The Pigeon2 IMU is automatically simulated using CTRE's Phoenix 6 simulation API:
```java
m_pigeonSim = m_pigeon.getSimState();
m_pigeonSim.setRawYaw(m_driveSim.getHeading().getDegrees());
```

The Pigeon2 provides:
- Yaw (heading) angle
- Angular velocity (turn rate)
- Pitch and roll (if needed)
- Robust CAN communication
- Easy integration with Phoenix Tuner X

### Odometry & Field Visualization
Odometry tracks robot position on the field:
- Updates every 20ms using encoders and gyro
- Displays on Glass/SmartDashboard Field2d widget
- Can be reset to any pose

### Branch Pattern for Real vs. Sim
The code uses `RobotBase.isSimulation()` to branch:
```java
public double getLeftDistanceMeters() {
    if (RobotBase.isSimulation()) {
        return m_driveSim.getLeftPositionMeters();
    }
    return m_leftEncoder.getPosition();
}
```

## Control Schemes

### Tank Drive (Default)
- Left joystick Y → Left side motors
- Right joystick Y → Right side motors
- Good for precise control and experienced drivers

### Arcade Drive
- Left joystick Y → Forward/backward
- Right joystick X → Turn left/right
- More intuitive for new drivers

Switch between them in `RobotContainer.java` by commenting/uncommenting the default command.

## Running in Simulation

1. **Start simulation**: `./gradlew simulateJava`
2. **Open Simulation GUI**
3. **Add Field2d widget**:
   - In Glass/SmartDashboard, find "Field" NetworkTables entry
   - Add Field2d widget to see robot position
4. **Drive with joystick**:
   - Connect Xbox controller or use keyboard
   - Robot position updates in real-time on field

## Telemetry Available

The subsystem publishes to SmartDashboard:
- **Drive/Left Distance (m)** - Left encoder position
- **Drive/Right Distance (m)** - Right encoder position
- **Drive/Left Velocity (m/s)** - Left wheel speed
- **Drive/Right Velocity (m/s)** - Right wheel speed
- **Drive/Heading (deg)** - Robot heading from gyro
- **Drive/Turn Rate (deg/s)** - Angular velocity
- **Drive/Pose** - Full 2D pose (x, y, rotation)
- **Drive/Left Current** - Current draw (simulated or real)
- **Drive/Right Current** - Current draw (simulated or real)
- **Field** - Field2d visualization

## Advanced Features

### Voltage Control
For advanced control (like feedforward), use voltage mode:
```java
m_drive.tankDriveVolts(leftVolts, rightVolts);
```

### Trajectory Following
This drivetrain is ready for trajectory following:
```java
DifferentialDriveWheelSpeeds speeds = m_drive.getWheelSpeeds();
Pose2d pose = m_drive.getPose();
// Use with RamseteController
```

### Current Limiting
Motors are configured with 40A current limit:
```java
config.smartCurrentLimit(40);
```

Adjust based on your breaker configuration.

## Required Dependencies

In your `build.gradle`, ensure you have:

```gradle
dependencies {
    // WPILib
    implementation wpi.java.deps.wpilib()
    implementation wpi.java.vendor.java()
    
    // REVLib for SparkMax
    implementation 'com.revrobotics.frc:REVLib-java:2025.0.0'
    
    // CTRE Phoenix 6 for Pigeon2
    implementation 'com.ctre.phoenix6:wpiapi-java:25.0.0'
}
```

Install Phoenix 6 vendor library using:
```
https://maven.ctr-electronics.com/release/com/ctre/phoenix6/latest/Phoenix6-frc2025-latest.json
```

## Common Simulation Issues

### Robot doesn't move in simulation
- Verify voltages are being applied: check `getAppliedOutput()`
- Check if mass/MOI are too large
- Ensure `update(0.020)` is being called in `simulationPeriodic()`

### Robot turns too fast/slow
- Adjust `ROBOT_MOI` (moment of inertia)
- Higher MOI = slower turning
- Lower MOI = faster turning

### Encoders always read zero
- Make sure you're reading from `m_driveSim` in simulation, not real encoders
- Check `RobotBase.isSimulation()` branching logic

### Field2d widget not showing up
- Make sure you've added "Field" to SmartDashboard
- Check that odometry is being updated in `periodic()`
- Verify `m_field.setRobotPose()` is being called

### Gyro not working in sim
- Ensure `m_gyroSim.setAngle()` is called in `simulationPeriodic()`
- Note: Gyro angle is negated (check your robot's convention)

## Tuning Your Simulation

To make simulation match your real robot:

1. **Measure physical constants accurately**:
   - Wheel diameter (measure actual, not nominal)
   - Track width (center to center of wheels)
   - Mass (weigh your robot)

2. **Verify gear ratios**:
   - Check gearbox documentation
   - Common ratios: 10.71:1, 8.45:1, 7.31:1

3. **Test and compare**:
   - Drive real robot forward 1 meter
   - Drive sim robot forward 1 meter
   - Adjust if they don't match

4. **Tune MOI**:
   - Command a spin in place
   - Compare real vs. sim turning speed
   - Adjust MOI until they match

## Integration with PathPlanner/Pathweaver

This drivetrain is compatible with path following:

```java
// Generate trajectory
Trajectory trajectory = TrajectoryGenerator.generateTrajectory(...);

// Follow with RamseteCommand
RamseteCommand ramseteCommand = new RamseteCommand(
    trajectory,
    m_drive::getPose,
    new RamseteController(),
    new SimpleMotorFeedforward(...),
    m_driveKinematics,
    m_drive::getWheelSpeeds,
    new PIDController(...),
    new PIDController(...),
    m_drive::tankDriveVolts,
    m_drive
);
```

## Additional Resources

- [WPILib DifferentialDrivetrainSim Docs](https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/physics-sim.html)
- [Differential Drive Kinematics](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/differential-drive-kinematics.html)
- [State-Space Guide (for advanced simulation)](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-intro.html)
- [REVLib Documentation](https://docs.revrobotics.com/brushless/spark-max/revlib)

## Next Steps

1. **Characterization**: Use SysId to measure kS, kV, kA constants
2. **Closed-loop control**: Add PID velocity control
3. **Path following**: Integrate RamseteController
4. **Vision**: Add pose estimation with cameras
5. **Auto aiming**: Combine drive with shooter for on-the-move shooting
