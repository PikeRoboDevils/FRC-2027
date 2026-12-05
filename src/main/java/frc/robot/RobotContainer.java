// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.Swerve.SwerveSubsystem;
import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...

  private SwerveSubsystem drivebase;

  private final AutoFactory autoFactory;
  private final AutoChooser autoChooser;


  private final CommandXboxController driver =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    drivebase = new SwerveSubsystem();

    autoFactory = new AutoFactory(
    drivebase::getPose,
    drivebase::resetPose,
    drivebase::followTrajectory,
    false,
    drivebase);

    
    configureBindings();
    autoFactory.warmupCmd();


    // Creates a new routine with the name "exampleRoutine"
    AutoRoutine routine = autoFactory.newRoutine("exampleRoutine");

    autoChooser = new AutoChooser();

    // Add options to the chooser
    autoChooser.addRoutine("Example Routine", this::exampleComplexAuto);
    // autoChooser.addCmd("Example Auto Command", this::autocommand );

    SmartDashboard.putData("Auto",autoChooser);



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

  /** AN EXAMPLE DO NOT USE <p>
   * Shows how routines/ complex autos are used
   * These arent necesarry to use but may be cleaner<p>
   * You can still load trajectorys and run them as commands this is not the only way  */
public AutoRoutine exampleComplexAuto() {
    AutoRoutine routine = autoFactory.newRoutine("ThinkingAuto");

    // Load the routine's trajectories
    AutoTrajectory driveToMiddle = routine.trajectory("1");
    AutoTrajectory driveToHub = routine.trajectory("2");
    AutoTrajectory driveAround = routine.trajectory("3");
    // Start of auto
    routine.active().onTrue(
        Commands.sequence(
            driveToMiddle.resetOdometry(),
            driveToMiddle.cmd()
        )
    );

    // Any Logic or Other commands go here
    Trigger atMiddle = driveToMiddle.done();
    atMiddle.and(()->false).onTrue(driveAround.cmd());// No Fuel
    atMiddle.and(()->true).onTrue(driveToHub.cmd()); // Has Fuel

    // Trigger atHub = driveToHub.done();
    // atHub.onTrue(shooter.shoot());

    return routine;
}

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // return autoFactory.trajectoryCmd("1");
    // return exampleComplexAuto().cmd();
    return autoChooser.selectedCommandScheduler();
  }
}
