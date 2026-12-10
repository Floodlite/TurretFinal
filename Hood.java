package frc.BotchoCheese.Subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.BotchoCheese.Constants.RobotMap;

public class Hood extends SubsystemBase {
    private final TalonFX hoodMotor;
    
    //Phoenix 6 position control request
    private final PositionVoltage hoodPositionRequest = new PositionVoltage(0).withEnableFOC(false);

    //Replace with your actual safe limits once tested
    private static final double MIN_ROTATIONS = 0.0; // e.g., flush against the hard stop (low shot)
    private static final double MAX_ROTATIONS = 5.0; // e.g., fully extended (high shot)

    public Hood() {
        hoodMotor = new TalonFX(RobotMap.HOOD_MOTOR_ID);

        TalonFXConfiguration config = new TalonFXConfiguration();

        //1. PID Tuning for Position Control (Tune kP on the robot)
        Slot0Configs pidConfigs = new Slot0Configs();
        pidConfigs.kP = 2.0; 
        pidConfigs.kI = 0.0;
        pidConfigs.kD = 0.0;
        config.Slot0 = pidConfigs;

        //2. Software Limits to prevent the hood from hyperextending
        SoftwareLimitSwitchConfigs softLimits = new SoftwareLimitSwitchConfigs();
        softLimits.ForwardSoftLimitEnable = true;
        softLimits.ForwardSoftLimitThreshold = MAX_ROTATIONS;
        softLimits.ReverseSoftLimitEnable = true;
        softLimits.ReverseSoftLimitThreshold = MIN_ROTATIONS;
        config.SoftwareLimitSwitch = softLimits;

        //3. Very low current limits since the hood is lightweight
        CurrentLimitsConfigs currentLimits = new CurrentLimitsConfigs();
        currentLimits.StatorCurrentLimit = 15.0; // Stall harmlessly if it hits something
        currentLimits.StatorCurrentLimitEnable = true;
        currentLimits.SupplyCurrentLimit = 10.0;
        currentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits = currentLimits;
        
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        hoodMotor.getConfigurator().apply(config);
    }

    /**
     * Helper to set the target position in motor rotations.
     * Clamps the request so you never ask the PID to push past the soft limits.
     */
    private void setTargetRotations(double targetRotations) {
        double clampedTarget = MathUtil.clamp(targetRotations, MIN_ROTATIONS, MAX_ROTATIONS);
        hoodMotor.setControl(hoodPositionRequest.withPosition(clampedTarget));
    }

    /**
     * Command factory to snap the hood to a specific target rotation.
     */
    public Command setHoodAngle(double targetRotations) {
        return this.run(
            () -> setTargetRotations(targetRotations)
        );
    }

    /**
     * Command factory for manual tweaking (e.g., D-Pad up/down).
     * Adds/subtracts from the current position.
     */
    public Command jogHood(double rotationsToMove) {
        return this.run(
            () -> {
                double currentTarget = hoodMotor.getPosition().getValueAsDouble();
                setTargetRotations(currentTarget + rotationsToMove);
            }
        );
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Hood/Position (Rot)", hoodMotor.getPosition().getValueAsDouble());
        SmartDashboard.putNumber("Hood/Target (Rot)", hoodMotor.getClosedLoopReference().getValueAsDouble());
        SmartDashboard.putNumber("Hood/Stator Current", hoodMotor.getStatorCurrent().getValueAsDouble());
    }
}
