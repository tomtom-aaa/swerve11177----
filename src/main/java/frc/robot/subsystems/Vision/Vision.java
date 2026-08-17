package frc.robot.subsystems.Vision;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Vision extends SubsystemBase {
    private static Vision inst;
    private final NetworkTable m_limelightTable;

    private Vision() {
        m_limelightTable = NetworkTableInstance.getDefault().getTable("limelight");
        register(); 
    }

    
    public int getQRNumber() {
        String rawData = m_limelightTable.getEntry("rawbarcode").getString("");
        if (rawData.isEmpty()) return -1;

        try {
            int number = Integer.parseInt(rawData.replaceAll("[^0-9]", ""));
            if (number == 9 || number == 10) {
                return number;
            }
        } catch (NumberFormatException e) {
           
        }
        return -1;
    }

    public static Vision getInstance() {
        inst = inst == null ? new Vision() : inst;
        return inst;
    }
}