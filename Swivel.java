package frc.BotchoCheese.Subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.BotchoCheese.Constants.RobotMap;

import edu.wpi.first.math.controller.PIDController;


public class Swivel extends SubsystemBase {
    private final TalonFX swivel;
    private CANcoder canCoder;
    private final DutyCycleOut swivelDuty  = new DutyCycleOut(0);

    //Angle controls
    private PIDController angleController;
    private double angleSetpoint; //Radians
    private double currentAngle;
    

    public Swivel() {
        swivel = new TalonFX(RobotMap.SWIVEL_MOTOR_ID);

        TalonFXConfiguration config = new TalonFXConfiguration();
        config.CurrentLimits.StatorCurrentLimit = 60;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        swivel.getConfigurator().apply(config);

        canCoder = new CANcoder(RobotMap.CANCODER_ID);
        angleController = new PIDController(0.5, 0.0, 0.0); //Safe placeholder values

        //Acceptable margin of error of 0.026 radians between the motor's current position and its target position
        //Accounts for friction, inertia, mechanical defects, dust, etc.
        angleController.setTolerance(Units.degreesToRadians(1.5));
        
        //Unlimited, 360-degree rotation
        //Example: If the swivel is at +175 degrees and needs to go to -175 degrees, it will turn the short way (10 degrees to get to 185) instead of the long way (350 degrees to get to 185)
        //WARNING: DO NOT USE THIS IF THERE ARE ANY HARD STOPS OR CABLE WRAP LIMITS IN PLACE
        angleController.enableContinuousInput(-Math.PI, Math.PI); 
    }

    //Turns the swivel
    private void setSwivelOutput(double percent) {
        double clamped = MathUtil.clamp(percent, -1.0, 1.0);
        swivel.setControl(swivelDuty.withOutput(clamped));
    }

    public double getCurrentAngleRadians() {
        double rotations = canCoder.getAbsolutePosition().getValueAsDouble();
        return MathUtil.angleModulus(Units.rotationsToRadians(rotations));
    }

    //Manual left/right control
    public Command runSwivel(double percent) {
        return this.startEnd(
            () -> setSwivelOutput(percent),
            () -> setSwivelOutput(0.0)
        );
    }

    //Automatically rotates the swivel to face a certain angle
    public Command swivelToDegree(double targetDegrees) {
        double targetRadians = MathUtil.angleModulus(Units.degreesToRadians(targetDegrees));

        return this.run(() -> {
                double currentRad = getCurrentAngleRadians();
                double pidOutput = angleController.calculate(currentRad, targetRadians);
                
                //Clamp max auto-rotation speed (e.g. 40%) for safety while tuning
                setSwivelOutput(MathUtil.clamp(pidOutput, -0.4, 0.4));
            })
            .beforeStarting(() -> {
                angleController.reset();
                angleController.setSetpoint(targetRadians);
            })
            .until(angleController::atSetpoint)
            .finallyDo(() -> setSwivelOutput(0.0));
    }

    public boolean isAtTarget() {
        return angleController.atSetpoint();
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Swivel Current", swivel.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Swivel Angle (Degrees)", Units.radiansToDegrees(getCurrentAngleRadians())); 
    }
}
