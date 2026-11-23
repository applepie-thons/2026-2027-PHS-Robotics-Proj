package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.SwerveDrive;

/**
 * Meant to be a background command that runs when no other commands are run.
 * 
 * Lets the robot be controlled by a controller; basically Teleop mode.
 */
public class SwerveControl extends Command {
    
    private final DoubleSupplier leftJoystickY;
    private final DoubleSupplier leftJoystickX;
    private final DoubleSupplier rightJoystickX;

    private SwerveDrive m_swerveDrive;

    public SwerveControl(DoubleSupplier leftJoystickY, DoubleSupplier leftJoystickX,
    DoubleSupplier rightJoystickX, SwerveDrive drive){
        this.leftJoystickY = leftJoystickY;
        this.leftJoystickX = leftJoystickX;
        this.rightJoystickX = rightJoystickX;
        
        this.m_swerveDrive = drive;

        addRequirements(drive);
    }


    @Override
    public void initialize(){
        
    }

    @Override
    public void execute(){

        double xSpeed = leftJoystickX.getAsDouble();
        double ySpeed = leftJoystickY.getAsDouble();
        double rotSpeed = rightJoystickX.getAsDouble();

        m_swerveDrive.SetModules(xSpeed, ySpeed, rotSpeed);
    }

    @Override
    public void end(boolean Interrupted){

    }

    @Override
    public boolean isFinished(){
        return false; // returns false always since it is a default command and shouldn't end itself
    }

}
