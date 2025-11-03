package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.DriveSubsystem;

public class RobotContainer {
    // Subsystems
    private final DriveSubsystem m_drive = new DriveSubsystem();
    
    // Controllers
    private final CommandXboxController m_driverController = new CommandXboxController(0);
    
    // Drive mode toggle
    private boolean m_isArcadeMode = false; // Start with tank drive
    
    public RobotContainer() {
        configureBindings();
        configureDefaultCommands();
    }
    
    private void configureDefaultCommands() {
        // Start with tank drive as default
        setTankDrive();
    }
    
    private void configureBindings() {
        // ===== DRIVER CONTROLS =====
        
        // Reset gyro with back button
        m_driverController.back()
            .onTrue(m_drive.resetGyroCommand());
        
        // Reset odometry to origin with start button
        m_driverController.start()
            .onTrue(m_drive.resetOdometryCommand(new Pose2d(0, 0, new Rotation2d())));
        
        // Toggle between tank and arcade drive with X button
        m_driverController.x()
            .onTrue(Commands.runOnce(() -> toggleDriveMode()));        
    }
    
    /**
     * Set the drive to tank drive mode
     */
    private void setTankDrive() {
        // Cancel the current command to force the new default to take over
        Command currentCommand = m_drive.getCurrentCommand();
        if (currentCommand != null) {
            currentCommand.cancel();
        }
        
        // Remove current default command
        m_drive.removeDefaultCommand();
        
        // Set new tank drive command
        m_drive.setDefaultCommand(
            m_drive.tankDriveCommand(
                () -> -m_driverController.getLeftY(),  // Negate for forward positive
                () -> -m_driverController.getRightY()
            )
        );
        m_isArcadeMode = false;
        System.out.println("Switched to TANK drive mode");
        SmartDashboard.putString("Drive Mode", "Tank");
    }
    
    /**
     * Set the drive to arcade drive mode
     */
    private void setArcadeDrive() {
        // Cancel the current command to force the new default to take over
        Command currentCommand = m_drive.getCurrentCommand();
        if (currentCommand != null) {
            currentCommand.cancel();
        }
        
        // Remove current default command
        m_drive.removeDefaultCommand();
        
        // Set new arcade drive command
        m_drive.setDefaultCommand(
            m_drive.arcadeDriveCommand(
                () -> -m_driverController.getLeftY(),   // Forward/backward
                () -> m_driverController.getRightX()    // Turn (positive = right turn)
            )
        );
        m_isArcadeMode = true;
        System.out.println("Switched to ARCADE drive mode");
        SmartDashboard.putString("Drive Mode", "Arcade");
    }
    
    /**
     * Toggle between tank and arcade drive modes
     */
    private void toggleDriveMode() {
        if (m_isArcadeMode) {
            setTankDrive();
        } else {
            setArcadeDrive();
        }
    }
    
    public Command getAutonomousCommand() {
        // Example autonomous: Drive forward for 2 seconds, then run shooter
        return Commands.sequence(
            Commands.runOnce(() -> System.out.println("Starting autonomous")),
            
            // Drive forward at 50% for 2 seconds
            Commands.run(() -> m_drive.arcadeDrive(0.5, 0), m_drive)
                .withTimeout(2.0),
            
            // Stop driving - using command factory
            m_drive.stopCommand(),
            
            // Wait 0.5 seconds
            Commands.waitSeconds(0.5),
                        
            Commands.runOnce(() -> System.out.println("Autonomous complete"))
        );
    }
}