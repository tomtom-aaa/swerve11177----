package frc.robot.subsystems;


import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;


import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;


import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class PasserSubsystem extends SubsystemBase {
    

    public static final int kPassRightMotorID = 24;
    public static final int kPassLeftMotorID = 23;
    public static final double kPassGearRatio = 1.5;
    public static final double kPassCirc = Inches.of(2.25).times(Math.PI).in(Meters);

    public static final Slot0Configs kPassPID = new Slot0Configs()
         .withKS(0.22)
         .withKV(0.279)
         .withKP(1.2)
         .withKD(0);

   
    public static final MotionMagicConfigs kPassMotionMagic = new MotionMagicConfigs()
         .withMotionMagicCruiseVelocity(50) 
         .withMotionMagicAcceleration(25)
         .withMotionMagicJerk(180);

    
    private final TalonFX passLeftMotor;
    private final TalonFX passRightMotor;
    private final MotionMagicVelocityVoltage passRequest;

    private static PasserSubsystem inst;

    
    private PasserSubsystem() {
        passLeftMotor = new TalonFX(kPassLeftMotorID);
        passRightMotor = new TalonFX(kPassRightMotorID);
        passRequest = new MotionMagicVelocityVoltage(0);
    
        
        TalonFXConfiguration leftConfig = new TalonFXConfiguration();
        leftConfig.MotorOutput
            .withNeutralMode(NeutralModeValue.Brake)
            .withInverted(InvertedValue.CounterClockwise_Positive);
        leftConfig.Feedback.withSensorToMechanismRatio(kPassGearRatio);
        leftConfig.Slot0 = kPassPID;
        leftConfig.MotionMagic = kPassMotionMagic; 
        passLeftMotor.getConfigurator().apply(leftConfig);
     
        
        TalonFXConfiguration rightConfig = new TalonFXConfiguration();
        rightConfig.MotorOutput
            .withNeutralMode(NeutralModeValue.Brake)
            .withInverted(InvertedValue.Clockwise_Positive);
        rightConfig.Feedback.withSensorToMechanismRatio(kPassGearRatio);
        rightConfig.Slot0 = kPassPID;
        rightConfig.MotionMagic = kPassMotionMagic; 
        passRightMotor.getConfigurator().apply(rightConfig);
    }

    
    
    public Command runPasserCommand(LinearVelocity targetSpeed) {
        return runEnd(
            () -> {
                
                double rps = targetSpeed.in(MetersPerSecond) / kPassCirc;
                passLeftMotor.setControl(passRequest.withVelocity(RotationsPerSecond.of(rps)));
                passRightMotor.setControl(passRequest.withVelocity(RotationsPerSecond.of(rps)));
            },
            () -> {
                
                passLeftMotor.stopMotor();
                passRightMotor.stopMotor();
            }
        );
    }

    
    public LinearVelocity getVelocity() {
        return MetersPerSecond.of(passLeftMotor.getVelocity().getValue().in(RotationsPerSecond) * kPassCirc);
    }

    @Override
    public void periodic() {
        
        SmartDashboard.putNumber("Passer/CurrentVelocity (mps)", getVelocity().in(MetersPerSecond));
    }

    
    public static PasserSubsystem getInstance() {
        if (inst == null) {
            inst = new PasserSubsystem();
        }
        return inst;
    }
}