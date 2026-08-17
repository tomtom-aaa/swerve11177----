/** 
package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSubsystem extends SubsystemBase {
    private final TalonFX intakeMotorleft = new TalonFX(24);
    private final TalonFX intakeMotorright = new TalonFX(25);

    public IntakeSubsystem (){

    }

    public Command runIntakeCommand(){
        return this.run(() -> {
            intakeMotorleft.setVoltage(-8.0);
            intakeMotorright.setVoltage(8.0);
        }).finallyDo(() ->{
            intakeMotorleft.setVoltage(0);
            intakeMotorright.setVoltage(0);
        });
    }

    public Command reverseIntakeCommand(){
        return this.run(() -> {
            intakeMotorleft.setVoltage(8.0);
            intakeMotorright.setVoltage(-8.0);
        }).finallyDo(() -> {
            intakeMotorleft.setVoltage(0);
            intakeMotorright.setVoltage(0);
        });
    }
}
    */
package frc.robot.subsystems;


import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.FeedForwardConfig;
import com.revrobotics.spark.config.MAXMotionConfig;
import com.revrobotics.spark.config.SoftLimitConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

public class IntakeSubsystem extends SubsystemBase {
    
    
    public static final int kUpMotorID = 44;         
    public static final int kTurnLeftMotorID = 20;   
    public static final int kTurnRightMotorID = 25;  

    public static final double kUpGearRatio = 1.0; 
    public static final Angle kUpOffset = Degrees.of(0);

    public static final double kUpRetractedPosition = 0.0;
    public static final double kUpDeployedPosition = 15.0;

    public static final FeedForwardConfig kUpFF = new FeedForwardConfig()
        .svag(0, 0, 0, 0);

    public static final MAXMotionConfig kUpMotion = new MAXMotionConfig()
        .cruiseVelocity(0)
        .maxAcceleration(0);

    public static final ClosedLoopConfig kUpPID = new ClosedLoopConfig()
        .pid(0, 0, 0)
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .apply(kUpFF).apply(kUpMotion);

    public static final SoftLimitConfig kUpLimit = new SoftLimitConfig()
        .forwardSoftLimit(0)
        .reverseSoftLimit(0)
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimitEnabled(true);

    public static final double kTurnGearRatio = 1.0;
    public static final double kTurnCirc = Inches.of(2.25).times(Math.PI).in(Meters);
    public static final double kTurnMaxVelocity = (100.0 / kTurnGearRatio) * kTurnCirc;

   
    private final SparkMax upMotor;
    private final TalonFX turnLeftMotor;  
    private final TalonFX turnRightMotor; 

    private static IntakeSubsystem inst;

    
    private IntakeSubsystem() {
        upMotor = new SparkMax(kUpMotorID, MotorType.kBrushless);
        turnLeftMotor = new TalonFX(kTurnLeftMotorID);
        turnRightMotor = new TalonFX(kTurnRightMotorID);

        
        SparkMaxConfig upConfig = new SparkMaxConfig();
        upConfig.apply(kUpPID);
        upConfig.apply(kUpLimit);
        upMotor.configure(upConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        
        TalonFXConfiguration turnLeftConfig = new TalonFXConfiguration();
        turnLeftConfig.MotorOutput
            .withNeutralMode(NeutralModeValue.Brake)
            .withInverted(InvertedValue.Clockwise_Positive);
        turnLeftMotor.getConfigurator().apply(turnLeftConfig);

        
        TalonFXConfiguration turnRightConfig = new TalonFXConfiguration();
        turnRightConfig.MotorOutput
            .withNeutralMode(NeutralModeValue.Brake)
            .withInverted(InvertedValue.CounterClockwise_Positive); 
        turnRightMotor.getConfigurator().apply(turnRightConfig);
    }

    
    public Command runIntakeCommand(double speed) {
        return this.runEnd(
            () -> {
                turnLeftMotor.set(speed);
                turnRightMotor.set(speed);
            },
            () -> {
                turnLeftMotor.stopMotor();
                turnRightMotor.stopMotor();
            }
        );
    }
    public Command setUpPositionCommand(double targetRotations) {
        return run(() -> {
            upMotor.getClosedLoopController().setReference(
                targetRotations, 
                ControlType.kMAXMotionPositionControl
            );
        });
    }

    public Command deployIntakeCommand() {
        return setUpPositionCommand(kUpDeployedPosition);
    }
    public Command retractIntakeCommand() {
        return setUpPositionCommand(kUpRetractedPosition);
    }

    public boolean isDeployed() {
        return Math.abs(upMotor.getEncoder().getPosition() - kUpDeployedPosition) < 2.0;
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Intake/UpMotorPosition", upMotor.getEncoder().getPosition());
    }

    public static IntakeSubsystem getInstance() {
        if (inst == null) {
            inst = new IntakeSubsystem();
        }
        return inst;
    }
}