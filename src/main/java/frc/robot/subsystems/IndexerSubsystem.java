/** 
package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class FeederSubsystem extends SubsystemBase {
    private final TalonFX feederMotor = new TalonFX(23);
    public FeederSubsystem(){

    }
    public Command runfeederCommand(){
        return this.run(()->{
            feederMotor.setVoltage(6);
        }).finallyDo(()->{
            feederMotor.setVoltage(0);
        });
    }
}
    */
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

public class IndexerSubsystem extends SubsystemBase {
    
    public static final int kIndexID = 31;
    public static final double kIndexGearRatio = 40.0 / 16.0;
    public static final double kIndexCirc = Inches.of(2.25).times(Math.PI).in(Meters);

    public static final Slot0Configs kIndexPID = new Slot0Configs()
        .withKS(0.35)
        .withKP(0.1)
        .withKV((12.4 / 100.0) * kIndexGearRatio);

    public static final MotionMagicConfigs kIndexMotionMagic = new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(50)
        .withMotionMagicAcceleration(25)
        .withMotionMagicJerk(180);

    private final TalonFX indexMotor;
    private final TalonFXConfiguration indexConfig;
    private final MotionMagicVelocityVoltage indexPID;

    private static IndexerSubsystem inst;

    private IndexerSubsystem() {
        indexMotor = new TalonFX(kIndexID);
        indexConfig = new TalonFXConfiguration();
        indexPID = new MotionMagicVelocityVoltage(0);

        indexConfig.MotorOutput
            .withNeutralMode(NeutralModeValue.Brake)
            .withInverted(InvertedValue.Clockwise_Positive);

        indexConfig.Feedback
            .withSensorToMechanismRatio(kIndexGearRatio);

        indexConfig.Slot0 = kIndexPID;
        indexConfig.MotionMagic = kIndexMotionMagic;

        indexMotor.getConfigurator().apply(indexConfig);
    } 

    public LinearVelocity getState() {
        return MetersPerSecond.of(indexMotor.getVelocity().getValue().in(RotationsPerSecond) * kIndexCirc);
    }
    
    /**
     * 💡 動態跟隨 Shooter 轉速的進彈指令
     * 運作時：實時讀取 Shooter 當前目標速度並以 60% 轉速進彈
     * 結束時：立刻煞車停止
     */
    public Command runAutoIndexCommand() {
        return runEnd(
            () -> {
                double shooterTargetMps = ShooterSubsystem.getInstance().targetSpeed.in(MetersPerSecond);
                double indexTargetMps = shooterTargetMps * -0.6;
                double targetRps = indexTargetMps / kIndexCirc;

                indexMotor.setControl(indexPID.withVelocity(RotationsPerSecond.of(targetRps)));
            },
            () -> indexMotor.stopMotor()
        );
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Indexer/Velocity (mps)", getState().in(MetersPerSecond));
    }

    public static IndexerSubsystem getInstance() {
        if (inst == null) {
            inst = new IndexerSubsystem();
        }
        return inst;
    }
}