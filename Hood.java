package frc.BotchoCheese.Subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.BotchoCheese.Constants.RobotMap;

//Mechanism visualization imports
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
//Simulation motor physics imports
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;


public class Hood extends SubsystemBase {
    private final TalonFX hoodMotor;
    
    //Phoenix 6 position control request
    private final PositionVoltage hoodPositionRequest = new PositionVoltage(0).withEnableFOC(false);

    //Replace with your actual safe limits once tested
    private static final double MIN_ROTATIONS = 0.0; // e.g., flush against the hard stop (low shot)
    private static final double MAX_ROTATIONS = 5.0; // e.g., fully extended (high shot)

    //Mechanism2d visualization (50x50 canvas)
    private final Mechanism2d hoodMech = new Mechanism2d(50, 50);
    //Anchor the hood pivot near the bottom left at X=10, Y=10
    private final MechanismRoot2d hoodRoot = hoodMech.getRoot("HoodRoot", 10, 10);
    //Create a red line 25 units long, thickness of 6
    private final MechanismLigament2d hoodLigament = hoodRoot.append(
        new MechanismLigament2d("HoodAngle", 25, 0, 6, new Color8Bit(Color.kRed))
    );
    private static final double HOOD_GEAR_RATIO = 10.0; //Motor rotations / output rotations
    private final DCMotorSim m_hoodSim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            DCMotor.getKrakenX60(1), //Simulates 1 motor
            0.002, // J (Moment of Inertia in kg*m^2) (placeholder number, find real value in CAD)
            HOOD_GEAR_RATIO
        ),
        DCMotor.getKrakenX60(1)
    );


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
        currentLimits.StatorCurrentLimit = 15.0; //Stall harmlessly if it hits something
        currentLimits.StatorCurrentLimitEnable = true;
        currentLimits.SupplyCurrentLimit = 10.0;
        currentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits = currentLimits;
        
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        hoodMotor.getConfigurator().apply(config);

        SmartDashboard.putData("Sim/HoodFromSide", hoodMech);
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
     * Command factory for manual tweaking (e.g. D-Pad up/down).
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

    /**
     * Automatically sets the hood to its resting position so that you don't have to manually set it down on startup every time
     * Ensures that the encoder always starts with the correct reading for 0.0
     * Call hood.homeHood() at the start of autonomous
     * Slowly drives the hood down until it stalls against the physical hard stop, then zeros the encoder so soft limits and setpoints are 100% accurate.
    */
    public Command homeHood() {
        DutyCycleOut homeRequest = new DutyCycleOut(-0.15); // 15% power downward
    
        return this.run(() -> {
                //Temporarily bypass soft limits while seeking the physical zero
                hoodMotor.setControl(homeRequest.withIgnoreSoftwareLimits(true));
            })
            //Stop automatically once the stator current spikes above 10 Amps (stalled on hard stop)
            .until(() -> hoodMotor.getStatorCurrent().getValueAsDouble() > 10.0)
            .finallyDo((interrupted) -> {
                hoodMotor.setControl(new DutyCycleOut(0.0));
                //Only zero the sensor if we actually hit the hard stop (wasn't canceled early)
                if (!interrupted) {
                    hoodMotor.setPosition(0.0);
                }
            });
    }

    public boolean isAtTarget() {
        double currentPos = hoodMotor.getPosition().getValueAsDouble();
        double targetPos = hoodMotor.getClosedLoopReference().getValueAsDouble();
        return Math.abs(targetPos - currentPos) < 0.05; 
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Hood/Position (Rot)", hoodMotor.getPosition().getValueAsDouble());
        SmartDashboard.putNumber("Hood/Target (Rot)", hoodMotor.getClosedLoopReference().getValueAsDouble());
        SmartDashboard.putNumber("Hood/Stator Current", hoodMotor.getStatorCurrent().getValueAsDouble());
    
        //Map the 0.0 -> 5.0 motor rotations to a 0 -> 60 degree visual angle
        double currentRotations = hoodMotor.getPosition().getValueAsDouble();
        double visualAngleDegrees = (currentRotations / MAX_ROTATIONS) * 60.0;
        hoodLigament.setAngle(visualAngleDegrees);
    }

    //Update motor simulation every timestep
    @Override
    public void simulationPeriodic() {
        var hoodSim = hoodMotor.getSimState();

        //1. Feed battery voltage and step the physics model forward by 20ms
        hoodSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        hoodPhysicsSim.setInputVoltage(hoodSim.getMotorVoltage());
        hoodPhysicsSim.update(0.020);

        //2. Convert output rotations to motor rotor rotations
        double motorRotations = hoodPhysicsSim.getAngularPositionRotations() * HOOD_GEAR_RATIO;
        double motorRps = Units.radiansToRotations(hoodPhysicsSim.getAngularVelocityRadPerSec()) * HOOD_GEAR_RATIO;

        //3. Write rotor position and velocity back to the simulated TalonFX
        hoodSim.setRawRotorPosition(motorRotations);
        hoodSim.setRotorVelocity(motorRps);
    }

    /*
    MAX_ROTATIONS CALIBRATION GUIDE
    1. Disable ForwardSoftLimitEnable temporarily.
    2. Push the hood all the way down against its bottom physical hard stop and turn the robot on (or call hoodMotor.setPosition(0.0)). This establishes 0.0 as your true physical bottom.
    3. Slowly jog the hood up using jogHood() until it reaches the highest angle you want before hitting the top hard stop.
    4. Read Hood/Position (Rot) from SmartDashboard, subtract 0.1 or 0.2 rotations as a safety buffer, and enter that as your MAX_ROTATIONS. Re-enable the soft limit.
    */
}