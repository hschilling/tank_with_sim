# FRC Shooter with REVLib Simulation Example

This example demonstrates how to create a shooter subsystem using REVLib's SparkMax controllers that works in both real hardware and WPILib simulation.

## Key Features

- ✅ Works on real hardware with CAN SparkMax controllers
- ✅ Works in WPILib simulation mode
- ✅ Open-loop control (percent output)
- ✅ Dual motor configuration (leader/follower)
- ✅ Proper telemetry for both real and simulated modes
- ✅ Command factory pattern (modern WPILib approach)

## Files Included

1. **ShooterSubsystem.java** - Main subsystem with simulation support and command factories
2. **RobotContainer.java** - Example button bindings using command factories

**Note:** RunShooter.java is no longer needed. Commands are now created using the command factory pattern built into ShooterSubsystem, which is the recommended WPILib approach as of 2024.

## How Simulation Works

The key to REVLib simulation is understanding that **SparkMax controllers work in simulation mode without any special configuration**. Here's how:

### In Simulation Mode:
- `SparkMax.set()` still accepts values, but doesn't control real hardware
- `SparkMax.getAppliedOutput()` returns the last value you set
- You need to manually simulate the physics using WPILib's simulation classes

### The Pattern:

```java
// 1. Set motor speed (works same in real and sim)
m_motor.set(speed);

// 2. In simulationPeriodic(), get the applied output
double voltage = m_motor.getAppliedOutput() * 12.0;

// 3. Apply voltage to WPILib simulation model
m_flywheelSim.setInputVoltage(voltage);
m_flywheelSim.update(0.020);

// 4. Read simulated values
double rpm = m_flywheelSim.getAngularVelocityRPM();
```

## Important Configuration Notes

### REVLib 2025 API Changes
This code uses the newer REVLib 2025 API with:
- `SparkMaxConfig` for configuration
- `SparkMax.configure()` for applying settings
- `config.follow()` for follower motors

### Motor IDs
Update these constants in `ShooterSubsystem.java`:
```java
private static final int SHOOTER_MOTOR_ID = 10;
private static final int FOLLOWER_MOTOR_ID = 11;
```

### Simulation Parameters
Adjust these for your specific mechanism:
```java
private static final double MOMENT_OF_INERTIA = 0.001; // kg*m^2
private static final double GEAR_RATIO = 1.0;
```

## Required Dependencies

In your `build.gradle`, ensure you have:

```gradle
dependencies {
    // WPILib
    implementation wpi.java.deps.wpilib()
    implementation wpi.java.vendor.java()
    
    // REVLib
    implementation 'com.revrobotics.frc:REVLib-java:2025.0.0'
}
```

## Running in Simulation

1. Start simulation: `./gradlew simulateJava`
2. Open Simulation GUI
3. Use keyboard/joystick in the GUI to trigger commands
4. Watch the "Shooter/Velocity RPM" in SmartDashboard/Shuffleboard

## What Makes This Work in Sim?

The magic happens in two places:

1. **`periodic()`** - Runs on both real and sim, displays telemetry
2. **`simulationPeriodic()`** - ONLY runs in simulation, updates physics model

The `RobotBase.isSimulation()` check allows the same code to:
- Read real encoder values on hardware
- Read simulated values in simulation

## Common Issues

### "No simulation data showing"
- Make sure you're calling `m_flywheelSim.update(0.020)` in `simulationPeriodic()`
- Check that SmartDashboard/Shuffleboard is connected

### "Motor doesn't spin in sim"
- Verify `getAppliedOutput()` is non-zero
- Check moment of inertia isn't too large
- Increase motor voltage or simulation time

### "Encoder values in sim are always 0"
- Remember: Real SparkMax encoders don't work in sim
- You must read from the `FlywheelSim` object instead
- Use `RobotBase.isSimulation()` to branch logic

## Command Factory Pattern

This code uses the **command factory pattern**, which is the modern WPILib recommended approach. Instead of a separate `RunShooter.java` command class, the subsystem provides factory methods:

```java
// In ShooterSubsystem.java
public Command runShooterCommand(double speed) {
    return startEnd(
        () -> setShooterSpeed(speed),
        () -> stop()
    ).withName("RunShooter-" + speed);
}
```

Benefits:
- ✅ Less boilerplate (no separate command files)
- ✅ Commands stay with their subsystem
- ✅ Follows WPILib 2024+ best practices
- ✅ Easier to add new commands

Usage in RobotContainer:
```java
// Old way (separate command class)
m_operatorController.a()
    .whileTrue(new RunShooter(m_shooter, 0.75));

// New way (command factory)
m_operatorController.a()
    .whileTrue(m_shooter.runShooterCommand(0.75));
```

## Extending This Example

### Add Closed-Loop Control
Replace open-loop with velocity PID:
```java
m_motor.getPIDController().setReference(targetRPM, 
    ControlType.kVelocity);
```

### Add More Realistic Simulation
- Add friction/drag forces
- Simulate motor heating
- Add encoder noise/latency

### Visualize in Simulation GUI
Use `Mechanism2d` to show shooter wheel spinning:
```java
Mechanism2d mechanism = new Mechanism2d(3, 3);
// Add visual representation
```

## Additional Resources

- [WPILib Simulation Docs](https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/index.html)
- [REVLib Documentation](https://docs.revrobotics.com/brushless/spark-max/revlib)
- [FlywheelSim JavaDoc](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/simulation/FlywheelSim.html)
