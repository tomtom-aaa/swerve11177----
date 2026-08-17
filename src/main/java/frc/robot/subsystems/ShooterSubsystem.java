package frc.robot.subsystems;

import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.signals.NeutralModeValue;
import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class ShooterSubsystem extends SubsystemBase {
    
    public static final int kShootRightMotorID = 22;
    public static final int kShootLeftMotorID = 21;
    public static final double kShootGearRatio = 1.3;
    public static final double kShootCirc = 0.1795; 
    public static final double kGravity = 9.807;

    public static final Slot0Configs kShootPID = new Slot0Configs()
        .withKS(0.19)
        .withKV(0.186)
        .withKP(0.75)
        .withKD(0);

    public static final MotionMagicConfigs kShootMotionMagic = new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(80) 
        .withMotionMagicAcceleration(40)
        .withMotionMagicJerk(550);

    public static final Transform3d kShootPlace = new Transform3d(
        Centimeters.of(0), Centimeters.of(50), Centimeters.of(0), new Rotation3d(Rotation2d.kZero)
    );

    public static final Transform3d kPlace = new Transform3d(
        Centimeters.of(0), Centimeters.of(0), Centimeters.of(0), Rotation3d.kZero
    );

    public static final Rotation2d kPitchAngle = Rotation2d.fromDegrees(18);

    private final TalonFX shootLeftMotor;
    private final TalonFX shootRightMotor;
    private final MotionMagicVelocityVoltage shootRequest;
    
    public LinearVelocity targetSpeed = MetersPerSecond.of(1);
    private static ShooterSubsystem inst;

    private ShooterSubsystem() {
        shootLeftMotor = new TalonFX(kShootLeftMotorID);
        shootRightMotor = new TalonFX(kShootRightMotorID);
        shootRequest = new MotionMagicVelocityVoltage(0);

        // 💡 修正 1：左馬達設定為 Coast (滑行模式)
        TalonFXConfiguration leftConfig = new TalonFXConfiguration();
        leftConfig.MotorOutput
            .withNeutralMode(NeutralModeValue.Coast)
            .withInverted(InvertedValue.Clockwise_Positive);
        leftConfig.Feedback.withSensorToMechanismRatio(kShootGearRatio);
        leftConfig.Slot0 = kShootPID;
        leftConfig.MotionMagic = kShootMotionMagic;
        shootLeftMotor.getConfigurator().apply(leftConfig);

        // 💡 修正 2：右馬達設定為 Coast (滑行模式)
        TalonFXConfiguration rightConfig = new TalonFXConfiguration();
        rightConfig.MotorOutput
            .withNeutralMode(NeutralModeValue.Coast)
            .withInverted(InvertedValue.CounterClockwise_Positive);
        rightConfig.Feedback.withSensorToMechanismRatio(kShootGearRatio);
        rightConfig.Slot0 = kShootPID;
        rightConfig.MotionMagic = kShootMotionMagic;
        shootRightMotor.getConfigurator().apply(rightConfig);
    }

    public LinearVelocity getVelocity() {
        return MetersPerSecond.of(shootLeftMotor.getVelocity().getValue().in(RotationsPerSecond) * kShootCirc);
    }

    public Command setState(LinearVelocity target) {
        return run(() -> {
            targetSpeed = target; 
            double targetRps = target.in(MetersPerSecond) / kShootCirc;
            
            shootLeftMotor.setControl(shootRequest.withVelocity(RotationsPerSecond.of(targetRps)));
            shootRightMotor.setControl(shootRequest.withVelocity(RotationsPerSecond.of(targetRps)));
        });
    }

    public Command shoot() {
        return runEnd(
            () -> {
                double distance = getDistanceToHub();
                
                double calculatedVelocity = Math.sqrt(
                    (kGravity * distance * distance) / 
                    (2 * Math.pow(kPitchAngle.getCos(), 2) * (distance * kPitchAngle.getTan()))
                );
                
                targetSpeed = MetersPerSecond.of(calculatedVelocity);
                double targetRps = calculatedVelocity / kShootCirc;

                shootLeftMotor.setControl(shootRequest.withVelocity(RotationsPerSecond.of(targetRps)));
                shootRightMotor.setControl(shootRequest.withVelocity(RotationsPerSecond.of(targetRps)));
            },
            // 💡 修正 3：切斷輸出，發送 NeutralOut 讓馬達靠慣性順暢滑行停止
            () -> {
                shootLeftMotor.setControl(new NeutralOut());
                shootRightMotor.setControl(new NeutralOut());
                targetSpeed = MetersPerSecond.of(0);
            }
        );
    }

    private double getDistanceToHub() {       
        return 1.8; 
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Shooter/CurrentVelocity (mps)", getVelocity().in(MetersPerSecond));
        SmartDashboard.putNumber("Shooter/TargetVelocity (mps)", targetSpeed.in(MetersPerSecond));
    }

    public static ShooterSubsystem getInstance() {
        if (inst == null) {
            inst = new ShooterSubsystem();
        }
        return inst;
    }

    public enum FieldPlace {
        HUB;

        public Pose3d getPose3d() {
            return switch (this) {
                case HUB -> 
                    DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue ? 
                        new Pose3d(Meters.of(15), Meters.of(4), Meters.of(3), Rotation3d.kZero) : 
                        new Pose3d();
            };
        }

        public Pose2d getPose2d() {
            return getPose3d().toPose2d();
        }
    }
}