//Imports
package frc.BotchoCheese.Subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.function.DoubleSupplier;

// import frc.BotchoCheese.Utils.LimelightHelpers; If time permits
import frc.BotchoCheese.Constants.RobotMap;

//Class Header
public class Shooter extends SubsystemBase {
  //Instance Variables
    // Closed-loop gains for Phoenix velocity control on the shooter wheels.
    private static final double SHOOTER_P_VALUE = 0.45;
    private static final double SHOOTER_I_VALUE = 0.0;
    private static final double SHOOTER_D_VALUE = 0.0;
    private static final double SHOOTER_S_VALUE = 0.2;
    private static final double SHOOTER_V_VALUE = 0.085;
    private static final double SHOOTER_A_VALUE = 0.015;
    private static final double SHOOTER_ACCELERATION = 400.0;
    private static final double SHOOTER_JERK = 4000.0;

    // Two back motors share one target; the right back motor follows the left back motor.
    private static final String SHOOTER_BACK_RPS_KEY = "Shooter/Back Actual RPS";
    private static final String SHOOTER_FRONT_RPS_KEY = "Shooter/Front Actual RPS";
    private static final String SHOOTER_BACK_TARGET_RPS_KEY = "Shooter/Back Target RPS";
    private static final String SHOOTER_FRONT_TARGET_RPS_KEY = "Shooter/Front Target RPS";
    private static final String SHOOTER_BACK_ERROR_RPS_KEY = "Shooter/Back Error RPS";
    private static final String SHOOTER_FRONT_ERROR_RPS_KEY = "Shooter/Front Error RPS";

    private final TalonFX backLeftShooter;
    private final TalonFX backRightShooter;
    private final TalonFX frontShooter;
    private double backTargetRps = 0.0;
    private double frontTargetRps = 0.0;

    //Constructor
    public Shooter() {
        backLeftShooter = new TalonFX(RobotMap.BACK_LEFT_SHOOTER_MOTOR_ID);
        backRightShooter = new TalonFX(RobotMap.BACK_RIGHT_SHOOTER_MOTOR_ID);
        frontShooter = new TalonFX(RobotMap.FRONT_SHOOTER_MOTOR_ID);
        // Apply basic configuration
        TalonFXConfiguration config = new TalonFXConfiguration();

        // Velocity gains are applied to all shooter motors.

        Slot0Configs shooterSlot0 = new Slot0Configs();
        shooterSlot0.kS = SHOOTER_S_VALUE;
        shooterSlot0.kV = SHOOTER_V_VALUE;
        shooterSlot0.kA = SHOOTER_A_VALUE;
        shooterSlot0.kP = SHOOTER_P_VALUE;
        shooterSlot0.kI = SHOOTER_I_VALUE;
        shooterSlot0.kD = SHOOTER_D_VALUE;
        config.Slot0 = shooterSlot0;
        config.MotionMagic.MotionMagicAcceleration = SHOOTER_ACCELERATION;
        config.MotionMagic.MotionMagicJerk = SHOOTER_JERK;
    
        CurrentLimitsConfigs currentLimits = new CurrentLimitsConfigs();
        currentLimits.StatorCurrentLimit = 40.0;
        currentLimits.StatorCurrentLimitEnable = true;
        currentLimits.SupplyCurrentLimit = 30.0; 
        currentLimits.SupplyCurrentLimitEnable = true;

        config.CurrentLimits = currentLimits;
        
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        // Preserve existing mechanism behavior while keeping positive command semantics in code.
        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        backLeftShooter.getConfigurator().apply(config);
        backRightShooter.getConfigurator().apply(config);
        frontShooter.getConfigurator().apply(config);

        /*POTENTIAL STALLING PROBLEM
        * Both motors face the same direction on the same side of the robot: Use MotorAlignmentValue.Aligned (or false)
        * Both motors face each other on opposite sides of a shaft: Use MotorAlignmentValue.Opposed (or true)
        */
        backRightShooter.setControl(new Follower(backLeftShooter.getDeviceID(), MotorAlignmentValue.Aligned));
    }

    private final MotionMagicVelocityVoltage shooterVelocityRequest = new MotionMagicVelocityVoltage(0);

    //Commands
    public Command shootRps(double... rpsValues) {
        double backRps = rpsValues.length > 0 ? rpsValues[0] : 75.0;
        double frontRps = rpsValues.length > 1 ? rpsValues[1] : backRps;
        return this.runEnd(
            () -> { //Run: Run motors
                setShooterSpeeds(backRps, frontRps);
            },
            () -> { //End: Reset targets and stop motors
                backTargetRps = 0.0;
                frontTargetRps = 0.0;
                backLeftShooter.stopMotor();
                frontShooter.stopMotor();
            }
        );
    }

    //Functions
    private void setShooterSpeeds(double backShooterTargetRps, double frontShooterTargetRps) {
        // backRightShooter follows backLeftShooter, so only two velocity commands are needed here.
        backTargetRps = backShooterTargetRps;
        frontTargetRps = frontShooterTargetRps;
        backLeftShooter.setControl(shooterVelocityRequest.withVelocity(backShooterTargetRps));
        frontShooter.setControl(shooterVelocityRequest.withVelocity(frontShooterTargetRps));
    }

    public Command shootRps(DoubleSupplier backRpsSupplier, DoubleSupplier frontRpsSupplier) {
        return this.runEnd(
            () -> setShooterSpeeds(backRpsSupplier.getAsDouble(), frontRpsSupplier.getAsDouble()),
            () -> { //Stop shooters
                backTargetRps = 0.0;
                frontTargetRps = 0.0;
                backLeftShooter.stopMotor();
                frontShooter.stopMotor();
            }
        );
    }

    //Returns whether or not the wheels are at their target running speed
    public boolean isAtSpeed() {
      double backError = Math.abs(backTargetRps - backLeftShooter.getVelocity().getValueAsDouble());
      double frontError = Math.abs(frontTargetRps - frontShooter.getVelocity().getValueAsDouble());
      return backTargetRps > 0.0 && backError < 2.0 && frontError < 2.0;
    }

    //Periodic
    @Override
    public void periodic() {
        // Phoenix velocity units are rotations per second (RPS).
        double backActualRps = backLeftShooter.getVelocity().getValueAsDouble();
        double frontActualRps = frontShooter.getVelocity().getValueAsDouble();
        SmartDashboard.putNumber(SHOOTER_BACK_RPS_KEY, backActualRps);
        SmartDashboard.putNumber(SHOOTER_FRONT_RPS_KEY, frontActualRps);
        SmartDashboard.putNumber(SHOOTER_BACK_TARGET_RPS_KEY, backTargetRps);
        SmartDashboard.putNumber(SHOOTER_FRONT_TARGET_RPS_KEY, frontTargetRps);
        SmartDashboard.putNumber(SHOOTER_BACK_ERROR_RPS_KEY, backTargetRps - backActualRps);
        SmartDashboard.putNumber(SHOOTER_FRONT_ERROR_RPS_KEY, frontTargetRps - frontActualRps);
    }
}
