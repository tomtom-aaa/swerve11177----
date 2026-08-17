package frc.robot.subsystems;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;

public class VisionAiming extends SubsystemBase {
    
 
    private final PhotonCamera cameraR = new PhotonCamera("CamR");
    private final PhotonCamera cameraL = new PhotonCamera("CamL");

    public VisionAiming() {
        
    }

 

    public PhotonPipelineResult getResultR() {
        return cameraR.getLatestResult();
    }

    public PhotonPipelineResult getResultL() {
        return cameraL.getLatestResult();
    }

  
    @Override
    public void periodic() {
      
        var resultR = cameraR.getLatestResult();
        var resultL = cameraL.getLatestResult();

        SmartDashboard.putBoolean("CamR 看到標籤", resultR.hasTargets());
        SmartDashboard.putBoolean("CamL 看到標籤", resultL.hasTargets());

        if (resultR.hasTargets()) {
            SmartDashboard.putNumber("CamR 標籤角度", resultR.getBestTarget().getYaw());
        }
    }
}