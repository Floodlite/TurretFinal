package frc.BotchoCheese.Subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.BotchoCheese.Constants.RobotMap;

import edu.wpi.first.math.controller.PIDController;


public class Swivel extends SubsystemBase {
    // Single motor that feeds notes from the conveyor path into the shooter.
    private final TalonFX swivel;

    // Phoenix request reused for percent-output commands.
    private final DutyCycleOut swivelDuty  = new DutyCycleOut(0);

    //Angle controls
    private PIDController angleController; //TODO: Determine if an angle controller is usable here
    private double angleSetpoint; //radians
    private double currentAngle;
    private CANcoder canCoder;

    public Feeder() {
        swivel = new TalonFX(RobotMap.SWIVEL_MOTOR_ID);

        TalonFXConfiguration config = new TalonFXConfiguration();

        config.CurrentLimits.StatorCurrentLimit = 60;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        swivel.getConfigurator().apply(config);

        //The through-bore encoder should work the same as the regular encoder in the pose
        canCoder = new CANCoder(RobotMap.CANCODER_ID); 
        
        //Angle controller configs(?)
        /*
        angleController = new PIDController(0, 0, 0); //PID values go here
        angleController.setTolerance(0.025);
        angleController.enableContinuousInput(-Math.PI, Math.PI);
        */
    }


    public Command runSwivel(double percent) {
        // Runs until the command ends, then stops the feeder motor.
        return this.startEnd(
            () -> swivel.setControl(swivelDuty.withOutput(Math.max(-1.0, Math.min(1.0, percent)))),
            () -> swivel.setControl(swivelDuty.withOutput(0.0))
        );
    }

    //TODO: Fix commadns to abide by the command syntax
    //Automatically rotates the swivel to face a certain angle
    public void swivelToDegree(double degrees) {
        //Clamp degrees
        if(degrees > 360.0) { degrees = 360.0; }
        else if(degrees < 0) { degrees = 0.0; }

        currentAngle = canCoder.getState().Pose.getRotation().getRadians(); //TODO: Find the GetRotation equivalent for the canCoder
        double angleToRotate = currentAngle - degrees.getRadians();

        if(Math.Abs(angleToRotate) <= 0.05) { return; } //Reject request if the swivel is already close enough to the target
        
        bool clockwiseRotation = true;
        if(angleToRotate < 0) { counterclockwiseRotation = false; }
        
        while(Math.abs(angleToRotate - currentAngle) > 0.08) {
            if(clockwiseRotation) {
                runSwivel(0.1);
            }
            else {
                runSwivel(-0.1);
            }
            
            currentAngle = canCoder.getState().Pose.getRotation().getRadians();
        }
        
        /*
        angleSetpoint = degrees.getRadians() + Math.PI + angleOffset;
        angleController.reset();
        angleController.setSetpoint(angleSetpoint);
        double currentAngle = drivetrainSubsystem.getState().Pose.getRotation().getRadians();
        double rotation = angleController.calculate(currentAngle, angleSetpoint);
        */
        
    }

    @Override
    public void Periodic() {
        SmartDashboard.putNumber("Swivel Current", swivel.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Swivel Rotation", currentAngle); 
    }
}
