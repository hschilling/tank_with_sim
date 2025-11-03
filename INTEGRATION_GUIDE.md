# Complete Integration Guide

This guide shows how all the pieces fit together for a complete robot with drive and shooter subsystems, using modern WPILib patterns.

## Project Structure

```
src/main/java/frc/robot/
├── Robot.java                      (standard WPILib robot class)
├── RobotContainer.java             (bindings and auto)
├── subsystems/
│   ├── DriveSubsystem.java         (tank drive with Pigeon2)
│   └── ShooterSubsystem.java       (flywheel shooter)
└── Constants.java                  (optional - for robot-wide constants)
```

**Note:** No separate `commands/` folder needed! All commands are created using command factories in the subsystems.

## Complete RobotContainer.java

```java
package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ShooterSubsystem;

public class RobotContainer {
    // Subsystems
    private final DriveSubsystem m_drive = new DriveSubsystem();
    private final ShooterSubsystem m_shooter = new ShooterSubsystem();
    
    // Controllers
    private final CommandXboxController m_driverController = new CommandXboxController(0);
    private final CommandXboxController m_operatorController = new CommandXboxController(1);
    
    public RobotContainer() {
        configureDefaultCommands();
        configureBindings();
    }
    
    private void configureDefaultCommands() {
        // Tank drive as default (using command factory)
        m_drive.setDefaultCommand(
            m_drive.tankDriveCommand(
                () -> -m_driverController.getLeftY(),
                () -> -m_driverController.getRightY()
            )
        );
        
        // Alternative: Arcade drive
        // m_drive.setDefaultCommand(
        //     m_drive.arcadeDriveCommand(
        //         () -> -m_driverController.getLeftY(),
        //         () -> -m_driverController.getRightX()
        //     )
        // );
    }
    
    private void configureBindings() {
        // === DRIVER CONTROLS ===
        m_driverController.back().onTrue(m_drive.resetGyroCommand());
        m_driverController.start().onTrue(
            m_drive.resetOdometryCommand(new Pose2d())
        );
        
        // === OPERATOR CONTROLS ===
        m_operatorController.rightTrigger()
            .whileTrue(m_shooter.runShooterCommand(1.0));
        m_operatorController.leftTrigger()
            .whileTrue(m_shooter.runShooterCommand(0.5));
        m_operatorController.a()
            .whileTrue(m_shooter.runShooterCommand(0.75));
    }
    
    public Command getAutonomousCommand() {
        return Commands.sequence(
            // Drive forward
            Commands.run(() -> m_drive.arcadeDrive(0.5, 0), m_drive)
                .withTimeout(2.0),
            m_drive.stopCommand(),
            
            // Shoot
            m_shooter.runShooterCommand(0.8).withTimeout(3.0)
        );
    }
}
```

## Key Design Patterns Used

### 1. Command Factories (Recommended 2024+)

Commands are created directly from subsystems:

```java
// In subsystem
public Command runShooterCommand(double speed) {
    return startEnd(
        () -> setShooterSpeed(speed),  // Initialize
        () -> stop()                    // End
    );
}

// In RobotContainer
m_shooter.runShooterCommand(0.8);
```

**Types of command factories:**
- `run(Runnable action)` - Runs continuously, never ends
- `runOnce(Runnable action)` - Runs once and ends immediately
- `startEnd(Runnable start, Runnable end)` - Runs start, continues, then runs end when interrupted

### 2. DoubleSupplier for Joystick Input

Suppliers allow commands to read values dynamically:

```java
m_drive.tankDriveCommand(
    () -> -m_driverController.getLeftY(),  // Supplier reads continuously
    () -> -m_driverController.getRightY()
)
```

The lambda `() -> value` creates a `DoubleSupplier` that's called every loop cycle.

### 3. Simulation Branching

Read from sim or real hardware automatically:

```java
public double getLeftDistanceMeters() {
    if (RobotBase.isSimulation()) {
        return m_driveSim.getLeftPositionMeters();
    }
    return m_leftEncoder.getPosition();
}
```

## Controller Button Mapping

### Driver (Port 0)
- **Left Stick Y**: Left drive (tank) or Forward (arcade)
- **Right Stick Y**: Right drive (tank) or Turn (arcade)
- **Back Button**: Reset gyro
- **Start Button**: Reset odometry

### Operator (Port 1)
- **Right Trigger**: Shooter 100%
- **Left Trigger**: Shooter 50%
- **A Button**: Shooter 75%

## Running the Robot

### Real Hardware
1. Deploy code: `./gradlew deploy`
2. Enable robot in Driver Station
3. Select TeleOperated or Autonomous
4. Drive and shoot!

### Simulation
1. Start sim: `./gradlew simulateJava`
2. Open Simulation GUI
3. Add "Field" widget to see robot position
4. Enable simulated joysticks or use keyboard
5. Watch telemetry in SmartDashboard

## Telemetry Reference

### Drive Telemetry
- `Drive/Left Distance (m)` - Left side position
- `Drive/Right Distance (m)` - Right side position
- `Drive/Left Velocity (m/s)` - Left side speed
- `Drive/Right Velocity (m/s)` - Right side speed
- `Drive/Heading (deg)` - Robot heading from Pigeon2
- `Drive/Turn Rate (deg/s)` - Angular velocity
- `Drive/Pose` - Full 2D position (x, y, heading)
- `Drive/Left Current` - Left side current draw
- `Drive/Right Current` - Right side current draw
- `Field` - Field2d visualization widget

### Shooter Telemetry
- `Shooter/Velocity RPM` - Shooter wheel speed
- `Shooter/Applied Output` - Motor power (-1 to 1)
- `Shooter/Motor Current` - Motor current draw
- `Shooter/Sim Current Draw` - Simulated current (sim only)

## Common Workflows

### Adding a New Command

**Old way (separate file):**
```java
// Create NewCommand.java
public class NewCommand extends Command { ... }

// Use in RobotContainer
new NewCommand(subsystem, param);
```

**New way (command factory):**
```java
// Add to subsystem
public Command newActionCommand(double param) {
    return runOnce(() -> doAction(param));
}

// Use in RobotContainer
m_subsystem.newActionCommand(0.5);
```

### Testing in Simulation

1. **Start simulation**
2. **Check NetworkTables**: Verify values are updating
3. **Test commands**: Trigger buttons and watch response
4. **Verify physics**: Does robot behave realistically?
5. **Tune constants**: Adjust until sim matches real robot

### Characterization Workflow

1. **Run SysId** on real robot
2. **Record constants**: kS, kV, kA
3. **Add to subsystem** for feedforward control
4. **Verify in sim**: Physics should match closely
5. **Deploy and test**: Tune PID if needed

## Advanced Patterns

### Combining Commands

```java
// Parallel (both at once)
Commands.parallel(
    m_drive.tankDriveCommand(...),
    m_shooter.runShooterCommand(0.8)
);

// Sequence (one after another)
Commands.sequence(
    m_drive.stopCommand(),
    m_shooter.runShooterCommand(0.8).withTimeout(2),
    m_drive.tankDriveCommand(...)
);

// Race (first to finish cancels others)
Commands.race(
    m_shooter.runShooterCommand(0.8),
    Commands.waitSeconds(5)
);
```

### Inline Commands

For simple actions, create commands inline:

```java
m_driverController.x()
    .onTrue(Commands.runOnce(() -> System.out.println("X pressed!")));

m_driverController.y()
    .whileTrue(Commands.run(() -> m_drive.arcadeDrive(0.3, 0), m_drive));
```

### Conditional Commands

```java
// Run different commands based on condition
m_driverController.a()
    .onTrue(Commands.either(
        m_shooter.runShooterCommand(1.0),  // If true
        m_shooter.runShooterCommand(0.5),  // If false
        () -> isHighSpeed()                 // Condition
    ));
```

## Troubleshooting

### "Default command ended"
**Problem**: Default command is ending when it shouldn't
**Solution**: Use `run()` not `runOnce()` for default commands

### "Command not running"
**Problem**: Button binding not working
**Solution**: 
- Check button trigger (`.onTrue()` vs `.whileTrue()`)
- Verify controller port numbers
- Test controller in Driver Station

### "Simulation not responding"
**Problem**: Robot doesn't move in sim
**Solution**:
- Check `simulationPeriodic()` is being called
- Verify voltage is being applied (check telemetry)
- Ensure `m_sim.update(0.020)` is called

### "Encoders reading wrong units"
**Problem**: Position is in rotations, not meters
**Solution**: Set conversion factors in SparkMax config:
```java
config.encoder.positionConversionFactor(POSITION_CONVERSION_FACTOR);
config.encoder.velocityConversionFactor(VELOCITY_CONVERSION_FACTOR);
```

## Next Steps

1. **Add closed-loop control**: Implement PID for velocity control
2. **Pathfinding**: Use PathPlanner or Pathweaver for auto
3. **Vision**: Add AprilTag detection for pose estimation
4. **Arm/Elevator**: Add more mechanisms using same patterns
5. **Characterize**: Run SysId and add feedforward

## Additional Resources

- [WPILib Command-Based Docs](https://docs.wpilib.org/en/stable/docs/software/commandbased/)
- [REVLib Documentation](https://docs.revrobotics.com/brushless/spark-max/revlib)
- [CTRE Phoenix 6 Docs](https://v6.docs.ctr-electronics.com/)
- [Chief Delphi](https://www.chiefdelphi.com/) - FRC community forums
