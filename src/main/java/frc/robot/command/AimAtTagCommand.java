package frc.robot.command;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.VisionAiming; 
import com.ctre.phoenix6.swerve.SwerveRequest;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/**
 * 自動鎖定 9 號或 10 號 AprilTag / QR Code，並保持 1.8 公尺距離的指令
 */
public class AimAtTagCommand extends Command {
    private final CommandSwerveDrivetrain m_drivetrain;
    private final VisionAiming m_vision; 

    // 旋轉 PID (角度控制)：Yaw 單位為度 (Degrees)
    private final PIDController m_thetaController = new PIDController(0.035, 0.0, 0.003);

    // 距離 PID (前後移動控制)：距離單位為公尺 (Meters)
    private final PIDController m_driveController = new PIDController(1.2, 0.0, 0.08);

    // 目標設定：正對標籤中心 (0度)，距離保持 1.8 公尺
    private final double TARGET_YAW = 0.0;
    private final double TARGET_DISTANCE_METERS = 1.8;

    // CTRE Swerve 控制請求 (機器人本體座標系)
    private final SwerveRequest.RobotCentric m_driveRequest = new SwerveRequest.RobotCentric();

    public AimAtTagCommand(CommandSwerveDrivetrain drivetrain, VisionAiming vision) {
        m_drivetrain = drivetrain;
        m_vision = vision;
        
        // 宣告佔用底盤與視覺子系統
        addRequirements(m_drivetrain, m_vision);
        
        // 設定 PID 容許誤差
        m_thetaController.setTolerance(1.0);   // 角度誤差在 1 度以內視為對準
        m_driveController.setTolerance(0.05); // 距離誤差在 5 公分以內視為抵達
    }

    @Override
    public void initialize() {
        // 重置 PID 狀態，避免上次殘留的誤差影響本次啟動
        m_thetaController.reset();
        m_driveController.reset();
    }

    @Override
    public void execute() {
        PhotonTrackedTarget validTarget = null;

        // 讀取左右相機結果
        PhotonPipelineResult resultR = m_vision.getResultR();
        PhotonPipelineResult resultL = m_vision.getResultL();

        // 優先在右相機尋找 9, 10, 25, 26 號標籤
        validTarget = findValidTarget(resultR);

        // 若右相機沒找到，改在左相機尋找 9, 10, 25, 26 號標籤
        if (validTarget == null) {
            validTarget = findValidTarget(resultL);
        }

        double velocityX = 0.0;
        double rotationalRate = 0.0;

        // 如果成功找到 9, 10, 25, 26 號標籤中的任意一個
        if (validTarget != null) {
            double activeTargetYaw = validTarget.getYaw();
            double activeDistanceMeters = validTarget.getBestCameraToTarget().getX();

            // 1. 計算旋轉對準速度
            rotationalRate = -m_thetaController.calculate(activeTargetYaw, TARGET_YAW);

            // 2. 計算前後距離維持速度 (距離大於 1.8m 時 forward，小於時 reverse)
            velocityX = -m_driveController.calculate(activeDistanceMeters, TARGET_DISTANCE_METERS);
        }

        // 安全限制：最高前進速度 1.5 m/s，最高旋轉速度 2.5 rad/s
        velocityX = Math.max(-1.5, Math.min(1.5, velocityX));
        rotationalRate = Math.max(-2.5, Math.min(2.5, rotationalRate));

        // 輸出操控指令給 Swerve 底盤
        m_drivetrain.setControl(
            m_driveRequest
                .withVelocityX(velocityX)
                .withVelocityY(0.0)
                .withRotationalRate(rotationalRate)
        );
    }

    /**
     * 從相機結果中尋找 ID 為 9, 10, 25, 26 的標籤
     */
    private PhotonTrackedTarget findValidTarget(PhotonPipelineResult result) {
        if (result != null && result.hasTargets()) {
            for (PhotonTrackedTarget target : result.getTargets()) {
                int id = target.getFiducialId();
                if (id == 9 || id == 10 || id == 25 || id == 26) {
                    return target;
                }
            }
        }
        return null;
    }

    @Override
    public void end(boolean interrupted) {
        // 鬆開按紐時鎖住 Swerve 輪子煞車
        m_drivetrain.setControl(new SwerveRequest.SwerveDriveBrake());
    }

    @Override
    public boolean isFinished() {
        return false; // 按住按鈕持續追蹤
    }
}