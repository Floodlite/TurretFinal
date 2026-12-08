package frc.BotchoCheese.Subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.BotchoCheese.Constants.RobotMap;


public class Swivel extends SubsystemBase {
    // Single motor that feeds notes from the conveyor path into the shooter.
    private final TalonFX swivel;

    // Phoenix request reused for percent-output commands.
    private final DutyCycleOut swivelDuty  = new DutyCycleOut(0);

    public Feeder() {
        swivel = new TalonFX(RobotMap.SWIVEL_MOTOR_ID);

        TalonFXConfiguration config = new TalonFXConfiguration();

        config.CurrentLimits.StatorCurrentLimit = 60;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        swivel.getConfigurator().apply(config);
    }


    public Command runSwivel(double percent) {
        // Runs until the command ends, then stops the feeder motor.
        return this.startEnd(
            () -> swivel.setControl(swivelDuty.withOutput(Math.max(-1.0, Math.min(1.0, percent)))),
            () -> swivel.setControl(swivelDuty.withOutput(0.0))
        );
    }

    public Command swivelToDegree(double degree) {
        //TODO
    }

    @Override
    public void Periodic() {
        //TODO
        //SmartDashboard.putNumber
    }
}
