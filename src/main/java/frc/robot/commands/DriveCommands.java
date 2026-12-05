package frc.robot.commands;

import static edu.wpi.first.units.Units.Rotation;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.PIDCommand;
import frc.robot.subsystems.Swerve.SwerveSubsystem;

public final class DriveCommands {
    
    public static Command resetGyro(SwerveSubsystem drivebase) {
        return Commands.runOnce(()->drivebase.setAngle(0),drivebase);
    }
    
    /**
     * Locks the drivebase by pointing wheels in an X shape
     * 
     * @param drivebase
     * @return Command to be run
     */
    public static Command lock(SwerveSubsystem drivebase) {
        return Commands.run(()->drivebase.lock(),drivebase);
    }

    /**
     * Directly turns Joystick inputs into ChasisSpeeds and runs it
     *  
     * @param drivebase
     * @return Command to be run
     */
    public static Command driveSimple(DoubleSupplier x,DoubleSupplier y,DoubleSupplier theta, SwerveSubsystem drivebase) {
        return Commands.run(()->{
      var speeds = drivebase.joystickSpeeds(x.getAsDouble(), y.getAsDouble(), theta.getAsDouble());
      drivebase.setChasisSpeeds(speeds);
    }, drivebase);
    }

    /** 
     * Drives the Robot in a Field Relative Way
     * @param drivebase
     * @return Command to be run
     */
    public static Command driveFieldRel(DoubleSupplier x,DoubleSupplier y,DoubleSupplier theta, SwerveSubsystem drivebase) {
        return Commands.run(()->{
      var speeds = drivebase.joystickSpeeds(x.getAsDouble(), y.getAsDouble(), theta.getAsDouble());
      drivebase.setChasisSpeeds(
        ChassisSpeeds.fromFieldRelativeSpeeds(speeds, drivebase.getAngle())
      );
    }, drivebase);
    }

    /** 
     * Not Implemented
     */
    public static Command driveDirectAngle(
        DoubleSupplier x,DoubleSupplier y,
        DoubleSupplier thetaX,DoubleSupplier thetaY,
        SwerveSubsystem drivebase ) 
    {
        return Commands.none();
    }

    /** 
     * ngl This just sounds cool to make 
     * 
     * Not Implemented
     * 
     */
    public static Command driveLikeTank(
        DoubleSupplier x,DoubleSupplier y,
        DoubleSupplier rightX,DoubleSupplier rightY,
        SwerveSubsystem drivebase ) 
    {
        return Commands.none();
    }





    private DriveCommands() {
    /* this classes isnt supposed to become an object */
    throw new UnsupportedOperationException("This is a utility class!");
  }
}
