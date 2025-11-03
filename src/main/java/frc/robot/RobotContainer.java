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
    private final DriveSubsystem drive = new DriveSubsystem();

    // Controllers
    private final CommandXboxController driverController = new CommandXboxController(0);

    // Drive mode toggle
    private boolean isArcadeMode = false; // Start with tank drive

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

        // Reset gyro with y button
        driverController.y().onTrue(drive.resetGyroCommand());

        // Reset odometry to origin with start button
        driverController
                .start()
                .onTrue(drive.resetOdometryCommand(new Pose2d(0, 0, new Rotation2d())));

        // Toggle between tank and arcade drive with a button
        driverController.a().onTrue(Commands.runOnce(() -> toggleDriveMode()));
    }

    /** Set the drive to tank drive mode */
    private void setTankDrive() {
        // Cancel the current command to force the new default to take over
        Command currentCommand = drive.getCurrentCommand();
        if (currentCommand != null) {
            currentCommand.cancel();
        }

        // Remove current default command
        drive.removeDefaultCommand();

        // Set new tank drive command
        drive.setDefaultCommand(
                drive.tankDriveCommand(
                        () -> -driverController.getLeftY(), // Negate for forward positive
                        () -> -driverController.getRightY()));
        isArcadeMode = false;
        System.out.println("Switched to TANK drive mode");
        SmartDashboard.putString("Drive Mode", "Tank");
    }

    /** Set the drive to arcade drive mode */
    private void setArcadeDrive() {
        // Cancel the current command to force the new default to take over
        Command currentCommand = drive.getCurrentCommand();
        if (currentCommand != null) {
            currentCommand.cancel();
        }

        // Remove current default command
        drive.removeDefaultCommand();

        // Set new arcade drive command
        drive.setDefaultCommand(
                drive.arcadeDriveCommand(
                        () -> -driverController.getLeftY(), // Forward/backward
                        () -> driverController.getRightX() // Turn (positive = right turn)
                        ));
        isArcadeMode = true;
        System.out.println("Switched to ARCADE drive mode");
        SmartDashboard.putString("Drive Mode", "Arcade");
    }

    /** Toggle between tank and arcade drive modes */
    private void toggleDriveMode() {
        if (isArcadeMode) {
            setTankDrive();
        } else {
            setArcadeDrive();
        }
    }

    public Command getAutonomousCommand() {
        // Example autonomous: Drive forward for 2 seconds
        return Commands.sequence(
                Commands.runOnce(() -> System.out.println("Starting autonomous")),

                // Drive forward at 50% for 2 seconds
                Commands.run(() -> drive.arcadeDrive(0.5, 0), drive).withTimeout(2.0),

                // Stop driving - using command factory
                drive.stopCommand(),

                // Wait 0.5 seconds
                Commands.waitSeconds(0.5),
                Commands.runOnce(() -> System.out.println("Autonomous complete")));
    }
}
