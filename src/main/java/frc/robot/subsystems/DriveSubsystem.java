package frc.robot.subsystems;

/**
 * Tank drive subsystem with encoder-only odometry.
 *
 * <p>REAL ROBOT: Uses only wheel encoders for odometry (no gyro). This means heading estimation is
 * based on the difference between left and right wheel distances. Less accurate for turning but
 * functional.
 *
 * <p>SIMULATION: Includes a simulated gyro for realistic behavior in sim.
 */
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.AnalogGyro;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.simulation.AnalogGyroSim;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;

public class DriveSubsystem extends SubsystemBase {
    // Hardware - Motors
    private final SparkMax leftLeader;
    private final SparkMax leftFollower;
    private final SparkMax rightLeader;
    private final SparkMax rightFollower;

    // Encoders
    private final RelativeEncoder leftEncoder;
    private final RelativeEncoder rightEncoder;

    // Gyro (simulation only - real robot uses encoder-only odometry)
    private AnalogGyro gyro;

    // Drive
    private final DifferentialDrive drive;

    // Odometry
    private final DifferentialDriveOdometry odometry;

    // Simulation
    private DifferentialDrivetrainSim driveSim;
    private AnalogGyroSim gyroSim;
    private final Field2d field;

    // Track commanded values for simulation (getAppliedOutput doesn't work reliably in sim)
    private double leftCommandedOutput = 0;
    private double rightCommandedOutput = 0;

    // Constants
    private static final int LEFT_LEADER_ID = 1;
    private static final int LEFT_FOLLOWER_ID = 2;
    private static final int RIGHT_LEADER_ID = 3;
    private static final int RIGHT_FOLLOWER_ID = 4;

    // Physical constants
    private static final double WHEEL_DIAMETER_METERS = Units.inchesToMeters(7.0);
    private static final double GEAR_RATIO = 10.71; // Standard WCP SS gearbox
    private static final double TRACK_WIDTH_METERS = Units.inchesToMeters(26.0);

    // Control constants
    private static final double JOYSTICK_DEADBAND = 0.05; // 5% deadband

    // Conversion factor: rotations to meters
    private static final double POSITION_CONVERSION_FACTOR =
            (WHEEL_DIAMETER_METERS * Math.PI) / GEAR_RATIO;

    // Conversion factor: RPM to meters per second
    private static final double VELOCITY_CONVERSION_FACTOR = POSITION_CONVERSION_FACTOR / 60.0;

    // Simulation constants
    private static final double ROBOT_MASS_KG = 60; // kg
    private static final double ROBOT_MOI = 7.5; // kg*m^2 (moment of inertia)

    public DriveSubsystem() {
        // Initialize motors
        leftLeader = new SparkMax(LEFT_LEADER_ID, MotorType.kBrushless);
        leftFollower = new SparkMax(LEFT_FOLLOWER_ID, MotorType.kBrushless);
        rightLeader = new SparkMax(RIGHT_LEADER_ID, MotorType.kBrushless);
        rightFollower = new SparkMax(RIGHT_FOLLOWER_ID, MotorType.kBrushless);

        // Configure left side
        SparkMaxConfig leftConfig = new SparkMaxConfig();
        leftConfig.idleMode(IdleMode.kBrake);
        leftConfig.smartCurrentLimit(40);
        leftConfig.inverted(false);
        leftConfig.encoder.positionConversionFactor(POSITION_CONVERSION_FACTOR);
        leftConfig.encoder.velocityConversionFactor(VELOCITY_CONVERSION_FACTOR);

        leftLeader.configure(
                leftConfig,
                SparkMax.ResetMode.kResetSafeParameters,
                SparkMax.PersistMode.kPersistParameters);

        // Configure left follower
        SparkMaxConfig leftFollowerConfig = new SparkMaxConfig();
        leftFollowerConfig.follow(leftLeader, false);
        leftFollowerConfig.idleMode(IdleMode.kBrake);
        leftFollowerConfig.smartCurrentLimit(40);

        leftFollower.configure(
                leftFollowerConfig,
                SparkMax.ResetMode.kResetSafeParameters,
                SparkMax.PersistMode.kPersistParameters);

        // Configure right side (inverted)
        SparkMaxConfig rightConfig = new SparkMaxConfig();
        rightConfig.idleMode(IdleMode.kBrake);
        rightConfig.smartCurrentLimit(40);
        rightConfig.inverted(true); // Right side is typically inverted
        rightConfig.encoder.positionConversionFactor(POSITION_CONVERSION_FACTOR);
        rightConfig.encoder.velocityConversionFactor(VELOCITY_CONVERSION_FACTOR);

        rightLeader.configure(
                rightConfig,
                SparkMax.ResetMode.kResetSafeParameters,
                SparkMax.PersistMode.kPersistParameters);

        // Configure right follower
        SparkMaxConfig rightFollowerConfig = new SparkMaxConfig();
        rightFollowerConfig.follow(rightLeader, false);
        rightFollowerConfig.idleMode(IdleMode.kBrake);
        rightFollowerConfig.smartCurrentLimit(40);

        rightFollower.configure(
                rightFollowerConfig,
                SparkMax.ResetMode.kResetSafeParameters,
                SparkMax.PersistMode.kPersistParameters);

        // Get encoders
        leftEncoder = leftLeader.getEncoder();
        rightEncoder = rightLeader.getEncoder();

        // Initialize drive
        drive = new DifferentialDrive(leftLeader, rightLeader);

        // Initialize simulation BEFORE odometry (odometry calls getGyroRotation2d which needs
        // driveSim)
        if (RobotBase.isSimulation()) {
            // Create gyro only in simulation
            gyro = new AnalogGyro(0);

            driveSim =
                    new DifferentialDrivetrainSim(
                            DCMotor.getNEO(2), // 2 NEO motors per side
                            GEAR_RATIO, // Gear ratio
                            ROBOT_MOI, // MOI
                            ROBOT_MASS_KG, // Mass
                            WHEEL_DIAMETER_METERS / 2.0, // Wheel radius
                            TRACK_WIDTH_METERS, // Track width
                            null // No measurement noise (can add later)
                            );

            gyroSim = new AnalogGyroSim(gyro);
        }

        // Initialize odometry (now safe to call getGyroRotation2d)
        odometry =
                new DifferentialDriveOdometry(
                        getGyroRotation2d(), getLeftDistanceMeters(), getRightDistanceMeters());

        // Initialize field for visualization
        field = new Field2d();
        SmartDashboard.putData("Field", field);

        resetEncoders();
    }

    /**
     * Tank drive control
     *
     * @param leftSpeed Left side speed from -1.0 to 1.0
     * @param rightSpeed Right side speed from -1.0 to 1.0
     */
    public void tankDrive(double leftSpeed, double rightSpeed) {
        // Apply deadband using WPILib's MathUtil
        leftSpeed = MathUtil.applyDeadband(leftSpeed, JOYSTICK_DEADBAND);
        rightSpeed = MathUtil.applyDeadband(rightSpeed, JOYSTICK_DEADBAND);

        drive.tankDrive(leftSpeed, rightSpeed, false);

        // Track commanded values for simulation
        leftCommandedOutput = leftSpeed;
        rightCommandedOutput = rightSpeed;
    }

    /**
     * Arcade drive control
     *
     * @param xSpeed Forward speed from -1.0 to 1.0
     * @param zRotation Rotation speed from -1.0 to 1.0
     */
    public void arcadeDrive(double xSpeed, double zRotation) {
        // Apply deadband using WPILib's MathUtil
        xSpeed = MathUtil.applyDeadband(xSpeed, JOYSTICK_DEADBAND);
        zRotation = MathUtil.applyDeadband(zRotation, JOYSTICK_DEADBAND);

        drive.arcadeDrive(xSpeed, zRotation, false);

        // DifferentialDrive computes left/right from arcade inputs
        // We need to track these for simulation
        // Simplified arcade math: left = xSpeed + zRotation, right = xSpeed - zRotation
        double leftSpeed = xSpeed + zRotation;
        double rightSpeed = xSpeed - zRotation;

        // Clamp to [-1, 1]
        leftSpeed = Math.max(-1.0, Math.min(1.0, leftSpeed));
        rightSpeed = Math.max(-1.0, Math.min(1.0, rightSpeed));

        leftCommandedOutput = leftSpeed;
        rightCommandedOutput = rightSpeed;
    }

    /**
     * Drive with voltage
     *
     * @param leftVolts Left side voltage
     * @param rightVolts Right side voltage
     */
    public void tankDriveVolts(double leftVolts, double rightVolts) {
        leftLeader.setVoltage(leftVolts);
        rightLeader.setVoltage(rightVolts);
        drive.feed(); // Feed the motor safety

        // Track commanded values for simulation (convert voltage to percent)
        leftCommandedOutput = leftVolts / 12.0;
        rightCommandedOutput = rightVolts / 12.0;
    }

    /** Stop the drivetrain */
    public void stop() {
        drive.tankDrive(0, 0);
        leftCommandedOutput = 0;
        rightCommandedOutput = 0;
    }

    /** Reset encoders to zero */
    public void resetEncoders() {
        leftEncoder.setPosition(0);
        rightEncoder.setPosition(0);
    }

    /**
     * Reset odometry to a specific pose
     *
     * @param pose The pose to reset to
     */
    public void resetOdometry(Pose2d pose) {
        resetEncoders();
        odometry.resetPosition(
                getGyroRotation2d(), getLeftDistanceMeters(), getRightDistanceMeters(), pose);

        if (RobotBase.isSimulation()) {
            driveSim.setPose(pose);
        }
    }

    /**
     * Get the current pose from odometry
     *
     * @return Current robot pose
     */
    public Pose2d getPose() {
        return odometry.getPoseMeters();
    }

    /**
     * Get wheel speeds
     *
     * @return Differential drive wheel speeds
     */
    public DifferentialDriveWheelSpeeds getWheelSpeeds() {
        if (RobotBase.isSimulation()) {
            return new DifferentialDriveWheelSpeeds(
                    driveSim.getLeftVelocityMetersPerSecond(),
                    driveSim.getRightVelocityMetersPerSecond());
        }
        return new DifferentialDriveWheelSpeeds(
                leftEncoder.getVelocity(), rightEncoder.getVelocity());
    }

    /**
     * Get left encoder distance in meters
     *
     * @return Left distance in meters
     */
    public double getLeftDistanceMeters() {
        if (RobotBase.isSimulation()) {
            return driveSim.getLeftPositionMeters();
        }
        return leftEncoder.getPosition();
    }

    /**
     * Get right encoder distance in meters
     *
     * @return Right distance in meters
     */
    public double getRightDistanceMeters() {
        if (RobotBase.isSimulation()) {
            return driveSim.getRightPositionMeters();
        }
        return rightEncoder.getPosition();
    }

    /**
     * Get gyro angle as Rotation2d On real robot: Returns zero (encoder-only odometry) In
     * simulation: Returns simulated gyro heading
     *
     * @return Gyro rotation
     */
    public Rotation2d getGyroRotation2d() {
        if (RobotBase.isSimulation()) {
            return driveSim.getHeading();
        }
        // Real robot: No gyro, return zero (odometry uses encoders only)
        return new Rotation2d();
    }

    /**
     * Get gyro angle in degrees On real robot: Returns 0 (encoder-only odometry) In simulation:
     * Returns simulated heading
     *
     * @return Gyro angle in degrees
     */
    public double getHeadingDegrees() {
        return getGyroRotation2d().getDegrees();
    }

    /** Reset gyro to zero On real robot: No-op (no gyro) In simulation: Resets simulated gyro */
    public void resetGyro() {
        if (RobotBase.isSimulation()) {
            gyro.reset();
        }
        // Real robot: Nothing to reset (no gyro)
    }

    /**
     * Get the turn rate in degrees per second On real robot: Returns 0 (no gyro) In simulation:
     * Returns simulated turn rate
     *
     * @return Turn rate
     */
    public double getTurnRate() {
        if (RobotBase.isSimulation()) {
            return gyro.getRate();
        }
        // Real robot: No gyro, return 0
        return 0.0;
    }

    @Override
    public void periodic() {
        // Update odometry
        odometry.update(getGyroRotation2d(), getLeftDistanceMeters(), getRightDistanceMeters());

        // Update field visualization
        field.setRobotPose(getPose());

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
        SmartDashboard.putNumber("Drive/Left Current", leftLeader.getOutputCurrent());
        SmartDashboard.putNumber("Drive/Right Current", rightLeader.getOutputCurrent());
    }

    @Override
    public void simulationPeriodic() {
        if (RobotBase.isSimulation()) {
            // Use tracked commanded values instead of getAppliedOutput (which doesn't work in
            // REVLib sim)
            double leftVoltage = leftCommandedOutput * 12.0;
            double rightVoltage = rightCommandedOutput * 12.0;

            // Debug telemetry - check if we're getting voltage
            SmartDashboard.putNumber("Drive/Sim Left Voltage", leftVoltage);
            SmartDashboard.putNumber("Drive/Sim Right Voltage", rightVoltage);
            SmartDashboard.putNumber("Drive/Sim Left Commanded", leftCommandedOutput);
            SmartDashboard.putNumber("Drive/Sim Right Commanded", rightCommandedOutput);

            // Set the inputs to the drivetrain simulation
            driveSim.setInputs(leftVoltage, rightVoltage);

            // Update the simulation forward in time
            driveSim.update(0.020); // 20ms timestep

            // Update gyro simulation
            gyroSim.setAngle(-driveSim.getHeading().getDegrees());

            // More debug telemetry
            SmartDashboard.putNumber("Drive/Sim Left Current", driveSim.getLeftCurrentDrawAmps());
            SmartDashboard.putNumber("Drive/Sim Right Current", driveSim.getRightCurrentDrawAmps());
            SmartDashboard.putNumber("Drive/Sim Left Position", driveSim.getLeftPositionMeters());
            SmartDashboard.putNumber("Drive/Sim Right Position", driveSim.getRightPositionMeters());
        }
    }

    // ==================== COMMAND FACTORIES ====================

    /**
     * Creates a command for tank drive control using suppliers for continuous input. This is the
     * recommended WPILib pattern for creating commands.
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
     * Creates a command for arcade drive control using suppliers for continuous input. This is the
     * recommended WPILib pattern for creating commands.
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
        return runOnce(() -> resetOdometry(pose)).withName("ResetOdometry");
    }
}
