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

//Mechanism visualization imports
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
//Simulation motor physics imports
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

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

    //Mechanism2d visualization (60x60 canvas)
    private final Mechanism2d swivelMech = new Mechanism2d(60, 60);
    //Center the turret at X=30, Y=30
    private final MechanismRoot2d swivelRoot = swivelMech.getRoot("SwivelRoot", 30, 30);
    //Create a blue line 20 units long, starting at 0 degrees, with a line thickness of 6
    private final MechanismLigament2d swivelLigament = swivelRoot.append(
        new MechanismLigament2d("SwivelAim", 20, 0, 6, new Color8Bit(Color.kBlue))
    );
    //Adjust SWIVEL_GEAR_RATIO to match your turret's total gear reduction (e.g., 20.0 for 20:1)
    private static final double SWIVEL_GEAR_RATIO = 20.0;
    private final DCMotorSim swivelPhysicsSim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            DCMotor.getKrakenX60(1), //Simulates 1 motor
            0.01, // J (Moment of Inertia in kg*m^2) (placeholder number, find real value in CAD)
            SWIVEL_GEAR_RATIO),
        DCMotor.getKrakenX60(1)
    );
    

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
    
        //Publish the canvas to SmartDashboard so you can see it
        SmartDashboard.putData("Sim/SwivelViewFromAbove", swivelMech);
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

    public Command runSwivel(java.util.function.DoubleSupplier percentSupplier) {
        return this.runEnd(
            () -> setSwivelOutput(percentSupplier.getAsDouble()),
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
        //Update the visual line to match the real (or simulated) turret angle
        swivelLigament.setAngle(Units.radiansToDegrees(getCurrentAngleRadians()));
    }

    //Update motor simulation every timestep
    @Override
    public void simulationPeriodic() {
        var talonSim = swivel.getSimState();
        var canCoderSim = canCoder.getSimState();

        //1. Feed battery voltage and read the voltage the TalonFX is outputting
        talonSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        swivelPhysicsSim.setInputVoltage(talonSim.getMotorVoltage());

        //2. Step the physics simulation forward by 20ms
        swivelPhysicsSim.update(0.020);

        //3. Update the TalonFX rotor sensor (motor shaft = output rotations * gear ratio)
        double turretRotations = swivelPhysicsSim.getAngularPositionRotations();
        double turretRps = Units.radiansToRotations(swivelPhysicsSim.getAngularVelocityRadPerSec());
        talonSim.setRawRotorPosition(turretRotations * SWIVEL_GEAR_RATIO);
        talonSim.setRotorVelocity(turretRps * SWIVEL_GEAR_RATIO);

        //4. Update the CANcoder (mounted 1:1 on the turret output shaft)
        canCoderSim.setRawPosition(turretRotations);
        canCoderSim.setVelocity(turretRps);
    }
}