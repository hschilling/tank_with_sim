package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.RelativeEncoder;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.sim.Pigeon2SimState;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.function.DoubleSupplier;

public class DriveSubsystem extends SubsystemBase {
    // Hardware - Motors
    private final SparkMax m_leftLeader;
    private final SparkMax m_leftFollower;
    private final SparkMax m_rightLeader;
    private final SparkMax m_rightFollower;
    
    // Encoders
    private final RelativeEncoder m_leftEncoder;
    private final RelativeEncoder m_rightEncoder;
    
    // IMU
    private final Pigeon2 m_pigeon;
    
    // Drive
    private final DifferentialDrive m_drive;
    
    // Odometry
    private final DifferentialDriveOdometry m_odometry;
    
    // Simulation
    private DifferentialDrivetrainSim m_driveSim;
    private Pigeon2SimState m_pigeonSim;
    private final Field2d m_field;
    
    // Track commanded values for simulation (getAppliedOutput doesn't work reliably in sim)
    private double m_leftCommandedOutput = 0;
    private double m_rightCommandedOutput = 0;
    
    // Constants
    private static final int LEFT_LEADER_ID = 1;
    private static final int LEFT_FOLLOWER_ID = 2;
    private static final int RIGHT_LEADER_ID = 3;
    private static final int RIGHT_FOLLOWER_ID = 4;
    private static final int PIGEON_ID = 9; // CAN ID for Pigeon2
    
    // Physical constants
    private static final double WHEEL_DIAMETER_METERS = Units.inchesToMeters(6.0);
    private static final double GEAR_RATIO = 10.71; // Standard WCP SS gearbox
    private static final double TRACK_WIDTH_METERS = Units.inchesToMeters(26.0);
    
    // Control constants
    private static final double JOYSTICK_DEADBAND = 0.05; // 5% deadband
    
    // Conversion factor: rotations to meters
    private static final double POSITION_CONVERSION_FACTOR = 
        (WHEEL_DIAMETER_METERS * Math.PI) / GEAR_RATIO;
    
    // Conversion factor: RPM to meters per second
    private static final double VELOCITY_CONVERSION_FACTOR = 
        POSITION_CONVERSION_FACTOR / 60.0;
    
    // Simulation constants
    private static final double ROBOT_MASS_KG = 60; // kg
    private static final double ROBOT_MOI = 7.5; // kg*m^2 (moment of inertia)
    
    public DriveSubsystem() {
        // Initialize motors
        m_leftLeader = new SparkMax(LEFT_LEADER_ID, MotorType.kBrushless);
        m_leftFollower = new SparkMax(LEFT_FOLLOWER_ID, MotorType.kBrushless);
        m_rightLeader = new SparkMax(RIGHT_LEADER_ID, MotorType.kBrushless);
        m_rightFollower = new SparkMax(RIGHT_FOLLOWER_ID, MotorType.kBrushless);
        
        // Configure left side
        SparkMaxConfig leftConfig = new SparkMaxConfig();
        leftConfig.idleMode(IdleMode.kBrake);
        leftConfig.smartCurrentLimit(40);
        leftConfig.inverted(false);
        leftConfig.encoder.positionConversionFactor(POSITION_CONVERSION_FACTOR);
        leftConfig.encoder.velocityConversionFactor(VELOCITY_CONVERSION_FACTOR);
        
        m_leftLeader.configure(leftConfig, SparkMax.ResetMode.kResetSafeParameters,
                               SparkMax.PersistMode.kPersistParameters);
        
        // Configure left follower
        SparkMaxConfig leftFollowerConfig = new SparkMaxConfig();
        leftFollowerConfig.follow(m_leftLeader, false);
        leftFollowerConfig.idleMode(IdleMode.kBrake);
        leftFollowerConfig.smartCurrentLimit(40);
        
        m_leftFollower.configure(leftFollowerConfig, SparkMax.ResetMode.kResetSafeParameters,
                                 SparkMax.PersistMode.kPersistParameters);
        
        // Configure right side (inverted)
        SparkMaxConfig rightConfig = new SparkMaxConfig();
        rightConfig.idleMode(IdleMode.kBrake);
        rightConfig.smartCurrentLimit(40);
        rightConfig.inverted(true); // Right side is typically inverted
        rightConfig.encoder.positionConversionFactor(POSITION_CONVERSION_FACTOR);
        rightConfig.encoder.velocityConversionFactor(VELOCITY_CONVERSION_FACTOR);
        
        m_rightLeader.configure(rightConfig, SparkMax.ResetMode.kResetSafeParameters,
                                SparkMax.PersistMode.kPersistParameters);
        
        // Configure right follower
        SparkMaxConfig rightFollowerConfig = new SparkMaxConfig();
        rightFollowerConfig.follow(m_rightLeader, false);
        rightFollowerConfig.idleMode(IdleMode.kBrake);
        rightFollowerConfig.smartCurrentLimit(40);
        
        m_rightFollower.configure(rightFollowerConfig, SparkMax.ResetMode.kResetSafeParameters,
                                  SparkMax.PersistMode.kPersistParameters);
        
        // Get encoders
        m_leftEncoder = m_leftLeader.getEncoder();
        m_rightEncoder = m_rightLeader.getEncoder();
        
        // Initialize Pigeon2 IMU
        m_pigeon = new Pigeon2(PIGEON_ID);
        m_pigeon.reset();
        
        // Initialize drive
        m_drive = new DifferentialDrive(m_leftLeader, m_rightLeader);
        m_drive.setSafetyEnabled(false); // Disable motor safety for better control
        
        // Initialize simulation BEFORE odometry (odometry calls getGyroRotation2d which needs m_driveSim)
        if (RobotBase.isSimulation()) {
            m_driveSim = new DifferentialDrivetrainSim(
                DCMotor.getNEO(2),           // 2 NEO motors per side
                GEAR_RATIO,                  // Gear ratio
                ROBOT_MOI,                   // MOI
                ROBOT_MASS_KG,               // Mass
                WHEEL_DIAMETER_METERS / 2.0, // Wheel radius
                TRACK_WIDTH_METERS,          // Track width
                null                         // No measurement noise (can add later)
            );
            
            m_pigeonSim = m_pigeon.getSimState();
        }
        
        // Initialize odometry (now safe to call getGyroRotation2d)
        m_odometry = new DifferentialDriveOdometry(
            getGyroRotation2d(),
            getLeftDistanceMeters(),
            getRightDistanceMeters()
        );
        
        // Initialize field for visualization
        m_field = new Field2d();
        SmartDashboard.putData("Field", m_field);
        
        resetEncoders();

        SmartDashboard.putData("DriveSubsystem", this);
    }
    
    /**
     * Tank drive control
     * @param leftSpeed Left side speed from -1.0 to 1.0
     * @param rightSpeed Right side speed from -1.0 to 1.0
     */
    public void tankDrive(double leftSpeed, double rightSpeed) {
        // Apply deadband using WPILib's MathUtil
        leftSpeed = MathUtil.applyDeadband(leftSpeed, JOYSTICK_DEADBAND);
        rightSpeed = MathUtil.applyDeadband(rightSpeed, JOYSTICK_DEADBAND);
        
        m_drive.tankDrive(leftSpeed, rightSpeed, false);
        
        // Track commanded values for simulation
        m_leftCommandedOutput = leftSpeed;
        m_rightCommandedOutput = rightSpeed;
    }
    
    /**
     * Arcade drive control
     * @param xSpeed Forward speed from -1.0 to 1.0
     * @param zRotation Rotation speed from -1.0 to 1.0
     */
    public void arcadeDrive(double xSpeed, double zRotation) {
        // Apply deadband using WPILib's MathUtil
        xSpeed = MathUtil.applyDeadband(xSpeed, JOYSTICK_DEADBAND);
        zRotation = MathUtil.applyDeadband(zRotation, JOYSTICK_DEADBAND);
        
        m_drive.arcadeDrive(xSpeed, zRotation, false);
        
        // DifferentialDrive computes left/right from arcade inputs
        // We need to track these for simulation
        // Simplified arcade math: left = xSpeed + zRotation, right = xSpeed - zRotation
        double leftSpeed = xSpeed + zRotation;
        double rightSpeed = xSpeed - zRotation;
        
        // Clamp to [-1, 1]
        leftSpeed = Math.max(-1.0, Math.min(1.0, leftSpeed));
        rightSpeed = Math.max(-1.0, Math.min(1.0, rightSpeed));
        
        m_leftCommandedOutput = leftSpeed;
        m_rightCommandedOutput = rightSpeed;
    }
    
    /**
     * Drive with voltage
     * @param leftVolts Left side voltage
     * @param rightVolts Right side voltage
     */
    public void tankDriveVolts(double leftVolts, double rightVolts) {
        m_leftLeader.setVoltage(leftVolts);
        m_rightLeader.setVoltage(rightVolts);
        m_drive.feed(); // Feed the motor safety
        
        // Track commanded values for simulation (convert voltage to percent)
        m_leftCommandedOutput = leftVolts / 12.0;
        m_rightCommandedOutput = rightVolts / 12.0;
    }
    
    /**
     * Stop the drivetrain
     */
    public void stop() {
        m_drive.tankDrive(0, 0);
        m_leftCommandedOutput = 0;
        m_rightCommandedOutput = 0;
    }
    
    /**
     * Reset encoders to zero
     */
    public void resetEncoders() {
        m_leftEncoder.setPosition(0);
        m_rightEncoder.setPosition(0);
    }
    
    /**
     * Reset odometry to a specific pose
     * @param pose The pose to reset to
     */
    public void resetOdometry(Pose2d pose) {
        resetEncoders();
        m_odometry.resetPosition(
            getGyroRotation2d(),
            getLeftDistanceMeters(),
            getRightDistanceMeters(),
            pose
        );
        
        if (RobotBase.isSimulation()) {
            m_driveSim.setPose(pose);
        }
    }
    
    /**
     * Get the current pose from odometry
     * @return Current robot pose
     */
    public Pose2d getPose() {
        return m_odometry.getPoseMeters();
    }
    
    /**
     * Get wheel speeds
     * @return Differential drive wheel speeds
     */
    public DifferentialDriveWheelSpeeds getWheelSpeeds() {
        if (RobotBase.isSimulation()) {
            return new DifferentialDriveWheelSpeeds(
                m_driveSim.getLeftVelocityMetersPerSecond(),
                m_driveSim.getRightVelocityMetersPerSecond()
            );
        }
        return new DifferentialDriveWheelSpeeds(
            m_leftEncoder.getVelocity(),
            m_rightEncoder.getVelocity()
        );
    }
    
    /**
     * Get left encoder distance in meters
     * @return Left distance in meters
     */
    public double getLeftDistanceMeters() {
        if (RobotBase.isSimulation()) {
            return m_driveSim.getLeftPositionMeters();
        }
        return m_leftEncoder.getPosition();
    }
    
    /**
     * Get right encoder distance in meters
     * @return Right distance in meters
     */
    public double getRightDistanceMeters() {
        if (RobotBase.isSimulation()) {
            return m_driveSim.getRightPositionMeters();
        }
        return m_rightEncoder.getPosition();
    }
    
    /**
     * Get gyro angle as Rotation2d
     * @return Gyro rotation
     */
    public Rotation2d getGyroRotation2d() {
        if (RobotBase.isSimulation()) {
            return m_driveSim.getHeading();
        }
        // Pigeon2 returns rotation directly
        return m_pigeon.getRotation2d();
    }
    
    /**
     * Get gyro angle in degrees
     * @return Gyro angle in degrees
     */
    public double getHeadingDegrees() {
        return getGyroRotation2d().getDegrees();
    }
    
    /**
     * Reset gyro to zero
     */
    public void resetGyro() {
        m_pigeon.reset();
        if (RobotBase.isSimulation()) {
            m_pigeonSim.setRawYaw(0);
        }
    }
    
    /**
     * Get the turn rate in degrees per second
     * @return Turn rate
     */
    public double getTurnRate() {
        if (RobotBase.isSimulation()) {
            return Math.toDegrees(m_driveSim.getHeading().getRadians());
        }
        // Phoenix 6: Use getAngularVelocityZWorld() instead of deprecated getRate()
        return m_pigeon.getAngularVelocityZWorld().getValueAsDouble();
    }
    
    @Override
    public void periodic() {
        // Update odometry
        m_odometry.update(
            getGyroRotation2d(),
            getLeftDistanceMeters(),
            getRightDistanceMeters()
        );
        
        // Update field visualization
        m_field.setRobotPose(getPose());
        
        // Get wheel speeds (works for both real and sim)
        DifferentialDriveWheelSpeeds speeds = getWheelSpeeds();
        
        // Telemetry
        SmartDashboard.putNumber("Drive/Left Distance (m)", getLeftDistanceMeters());
        SmartDashboard.putNumber("Drive/Right Distance (m)", getRightDistanceMeters());
        SmartDashboard.putNumber("Drive/Left Velocity (m/s)", speeds.leftMetersPerSecond);
        SmartDashboard.putNumber("Drive/Right Velocity (m/s)", speeds.rightMetersPerSecond);
        SmartDashboard.putNumber("Drive/Heading (deg)", getHeadingDegrees());
        SmartDashboard.putNumber("Drive/Turn Rate (deg/s)", getTurnRate());
        SmartDashboard.putString("Drive/Pose", getPose().toString());
        SmartDashboard.putNumber("Drive/Left Current", m_leftLeader.getOutputCurrent());
        SmartDashboard.putNumber("Drive/Right Current", m_rightLeader.getOutputCurrent());
    }
    
    @Override
    public void simulationPeriodic() {
        if (RobotBase.isSimulation()) {
            // Use tracked commanded values instead of getAppliedOutput (which doesn't work in REVLib sim)
            double leftVoltage = m_leftCommandedOutput * 12.0;
            double rightVoltage = m_rightCommandedOutput * 12.0;
            
            // Debug telemetry - check if we're getting voltage
            SmartDashboard.putNumber("Drive/Sim Left Voltage", leftVoltage);
            SmartDashboard.putNumber("Drive/Sim Right Voltage", rightVoltage);
            SmartDashboard.putNumber("Drive/Sim Left Commanded", m_leftCommandedOutput);
            SmartDashboard.putNumber("Drive/Sim Right Commanded", m_rightCommandedOutput);
            
            // Set the inputs to the drivetrain simulation
            m_driveSim.setInputs(leftVoltage, rightVoltage);
            
            // Update the simulation forward in time
            m_driveSim.update(0.020); // 20ms timestep
            
            // Update Pigeon2 simulation
            m_pigeonSim.setRawYaw(m_driveSim.getHeading().getDegrees());
            
            // More debug telemetry
            SmartDashboard.putNumber("Drive/Sim Left Current", m_driveSim.getLeftCurrentDrawAmps());
            SmartDashboard.putNumber("Drive/Sim Right Current", m_driveSim.getRightCurrentDrawAmps());
            SmartDashboard.putNumber("Drive/Sim Left Position", m_driveSim.getLeftPositionMeters());
            SmartDashboard.putNumber("Drive/Sim Right Position", m_driveSim.getRightPositionMeters());
        }
    }
    
    // ==================== COMMAND FACTORIES ====================
    
    /**
     * Creates a command for tank drive control using suppliers for continuous input.
     * This is the recommended WPILib pattern for creating commands.
     * 
     * @param leftSpeed Supplier for left side speed (-1.0 to 1.0)
     * @param rightSpeed Supplier for right side speed (-1.0 to 1.0)
     * @return A command that drives the robot using tank drive
     */
    public Command tankDriveCommand(DoubleSupplier leftSpeed, DoubleSupplier rightSpeed) {
        return run(() -> tankDrive(leftSpeed.getAsDouble(), rightSpeed.getAsDouble()))
            .withName("TankDrive");
    }
    
    /**
     * Creates a command for arcade drive control using suppliers for continuous input.
     * This is the recommended WPILib pattern for creating commands.
     * 
     * @param xSpeed Supplier for forward/backward speed (-1.0 to 1.0)
     * @param zRotation Supplier for rotation speed (-1.0 to 1.0)
     * @return A command that drives the robot using arcade drive
     */
    public Command arcadeDriveCommand(DoubleSupplier xSpeed, DoubleSupplier zRotation) {
        return run(() -> arcadeDrive(xSpeed.getAsDouble(), zRotation.getAsDouble()))
            .withName("ArcadeDrive");
    }
    
    /**
     * Creates a command to stop the drivetrain.
     * 
     * @return A command that stops the drivetrain
     */
    public Command stopCommand() {
        return runOnce(() -> stop()).withName("StopDrive");
    }
    
    /**
     * Creates a command to reset the gyro to zero.
     * 
     * @return A command that resets the gyro
     */
    public Command resetGyroCommand() {
        return runOnce(() -> resetGyro()).withName("ResetGyro");
    }
    
    /**
     * Creates a command to reset odometry to a specific pose.
     * 
     * @param pose The pose to reset to
     * @return A command that resets odometry
     */
    public Command resetOdometryCommand(Pose2d pose) {
        return runOnce(() -> resetOdometry(pose))
            .withName("ResetOdometry");
    }
}