// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.Autos;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.Swerve.SwerveSubsystem;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...

  private SwerveSubsystem drivebase;



  private final CommandXboxController driver =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    drivebase = new SwerveSubsystem();

    configureBindings();


  }

  /**
   * This Function is to seperate all controller code from robot operation 
   * code should be run after: subsystems are created, and before: any thing that requires controls to work <p>
   * Scroll down to find me and change The Controls
   */
  private void configureBindings() {

// Drive Command
drivebase.setDefaultCommand(DriveCommands.driveSimple(()->driver.getLeftX(), ()-> driver.getLeftY(), ()-> driver.getRightX(), drivebase));

    driver.b().onTrue(DriveCommands.resetGyro(drivebase));

    driver.x().whileTrue(DriveCommands.lock(drivebase));


  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return Autos.exampleAuto(); // Does Nothing
  }
}
