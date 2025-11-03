# Quick Simulation Reference Guide

## The Magic Pattern for REVLib Simulation

Every simulated mechanism follows this pattern:

```java
// 1. HARDWARE SETUP (same for real and sim)
SparkMax motor = new SparkMax(id, MotorType.kBrushless);
motor.configure(config, ...);

// 2. SIMULATION SETUP (only in constructor)
if (RobotBase.isSimulation()) {
    m_sim = new SomeWPILibSim(...);
}

// 3. CONTROL (same for real and sim)
motor.set(speed);  // or motor.setVoltage(volts);

// 4. simulationPeriodic() - UPDATE PHYSICS
@Override
public void simulationPeriodic() {
    // Get what you commanded
    double voltage = motor.getAppliedOutput() * 12.0;
    
    // Update simulation
    m_sim.setInput(voltage);
    m_sim.update(0.020);
}

// 5. READING VALUES - BRANCH FOR REAL VS SIM
public double getValue() {
    if (RobotBase.isSimulation()) {
        return m_sim.getSimulatedValue();
    }
    return motor.getEncoder().getPosition();
}
```

## Available WPILib Simulation Classes

### Motors & Mechanisms
- `FlywheelSim` - Single rotating mass (shooters, flywheels)
- `DCMotorSim` - Generic DC motor
- `ElevatorSim` - Linear elevator mechanism
- `SingleJointedArmSim` - Rotating arm
- `DifferentialDrivetrainSim` - Tank drive
- `SwerveDrivetrainSim` - Swerve drive (2025+)

### Sensors
- `ADXRS450_GyroSim` - Gyroscope
- `AnalogGyroSim` - Analog gyro
- `EncoderSim` - Quadrature encoder
- `DutyCycleEncoderSim` - Absolute encoder

### Pneumatics
- `CTREPCMSim` - CTRE PCM
- `REVPHSim` - REV Pneumatic Hub

## Quick Conversions

### Rotations to Distance
```java
double meters = rotations * (Math.PI * wheelDiameter) / gearRatio;
```

### RPM to Meters per Second
```java
double metersPerSec = rpm * (Math.PI * wheelDiameter) / (gearRatio * 60.0);
```

### Radians per Second to RPM
```java
double rpm = radiansPerSec * 60.0 / (2.0 * Math.PI);
```

## Common Motor Configurations

### NEO Motor
```java
DCMotor.getNEO(numMotors)
```

### NEO 550
```java
DCMotor.getNeo550(numMotors)
```

### CIM
```java
DCMotor.getCIM(numMotors)
```

### Falcon 500
```java
DCMotor.getFalcon500(numMotors)
```

## Typical Physical Constants

### Drivetrain
- **Wheel Diameter**: 4-6 inches (common)
- **Track Width**: 22-28 inches (common)
- **Robot Mass**: 40-70 kg (common)
- **Gear Ratio**: 7.31:1 to 12.75:1 (common)
- **MOI**: 1-10 kg*m² (depends on size/mass distribution)

### Shooter
- **Flywheel Diameter**: 4-6 inches
- **Flywheel Mass**: 0.2-2 kg
- **MOI**: 0.0005-0.005 kg*m² (depends on mass & radius)
- **Gear Ratio**: 1:1 to 2:1 (often direct drive)

### Elevator
- **Carriage Mass**: 5-20 kg
- **Drum Diameter**: 1-2 inches
- **Gear Ratio**: 10:1 to 50:1
- **Min Height**: 0 meters
- **Max Height**: 1-2 meters

### Arm
- **Arm Length**: 0.3-1.0 meters
- **Arm Mass**: 3-10 kg
- **Gear Ratio**: 100:1 to 300:1
- **MOI**: 0.1-3 kg*m²

## Debugging Checklist

### ❌ Nothing happens in simulation
- [ ] Is `simulationPeriodic()` being called?
- [ ] Is `m_sim.update(0.020)` being called?
- [ ] Are you checking `RobotBase.isSimulation()`?
- [ ] Is voltage actually being applied? (check `getAppliedOutput()`)

### ❌ Values are way off
- [ ] Check unit conversions (meters vs. inches, radians vs. degrees)
- [ ] Verify gear ratio
- [ ] Verify physical constants (mass, MOI, dimensions)
- [ ] Check if encoder conversion factors are set correctly

### ❌ Physics seems wrong
- [ ] Is MOI too large/small? (affects acceleration)
- [ ] Is mass too large/small? (affects acceleration)
- [ ] Is gear ratio correct?
- [ ] Are you using the right motor model? (NEO vs. CIM vs. Falcon)

### ❌ Encoders stuck at zero
- [ ] Are you reading from `m_sim` in simulation?
- [ ] Did you forget the `if (RobotBase.isSimulation())` check?
- [ ] Is the simulation actually running? (check other telemetry)

## SmartDashboard Tips

### Essential Telemetry
Always publish these values:
```java
SmartDashboard.putNumber("Sub/Applied Output", motor.getAppliedOutput());
SmartDashboard.putNumber("Sub/Velocity", getVelocity());
SmartDashboard.putNumber("Sub/Position", getPosition());
SmartDashboard.putBoolean("Sub/Is Simulation", RobotBase.isSimulation());
```

### Sim-Specific Telemetry
Add in `simulationPeriodic()`:
```java
SmartDashboard.putNumber("Sub/Sim Current", m_sim.getCurrentDrawAmps());
SmartDashboard.putNumber("Sub/Sim Voltage", appliedVoltage);
```

## Performance Tips

### Simulation is slow
- Reduce number of NetworkTables entries
- Increase simulation timestep (but stay below 50ms)
- Disable visualization you don't need
- Use lower-fidelity physics models

### Simulation is jittery
- Ensure timestep matches actual loop time (0.020 for 20ms)
- Don't update simulation multiple times per cycle
- Check for race conditions in sensor reading

## REVLib-Specific Notes

### SparkMax in Simulation
- `set()`, `setVoltage()`, `getAppliedOutput()` all work normally
- `getEncoder()` methods return 0 (encoders don't work in sim)
- `getOutputCurrent()` returns 0 (use sim current instead)
- `getPIDController()` works, but you must read simulated sensors

### Follower Motors in Sim
- Follower motors automatically copy leader
- No special simulation needed
- Just simulate the leader motor

### Configuration Persistence
- Config changes work immediately in sim
- No CAN delays or retry logic needed
- Parameters persist between runs if set to `kPersistParameters`

## Example Measurement Workflow

1. **Run real robot**: Drive forward 1 meter (or 10 rotations, etc.)
2. **Record telemetry**: Note encoder values, time, velocity
3. **Run simulation**: Execute same commands
4. **Compare results**: Adjust constants until they match
5. **Iterate**: Repeat for different maneuvers (turning, etc.)

## Quick Math Reference

### Moment of Inertia (MOI)
- **Point mass**: `I = m * r²`
- **Disk**: `I = 0.5 * m * r²`
- **Ring**: `I = m * r²`
- **Rectangle** (about center): `I = m * (w² + h²) / 12`

### Estimating Robot MOI
```
MOI ≈ mass * (trackWidth/2)² * k
where k is a factor between 0.5 (mass at center) and 1.0 (mass at edges)
```

Common k values:
- Compact robot with centered battery: k ≈ 0.5-0.6
- Average robot: k ≈ 0.7
- Robot with heavy mechanisms at corners: k ≈ 0.8-1.0

## Resources

- WPILib Docs: https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/
- State-Space Intro: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/
- REVLib Docs: https://docs.revrobotics.com/brushless/spark-max/revlib
- Physics Formulas: https://en.wikipedia.org/wiki/List_of_moments_of_inertia
