package frc.robot.subsystems;

import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.Solenoid;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class PneumaticsSubsystem extends SubsystemBase{
    private final Solenoid m_Solenoid0 = new Solenoid(PneumaticsModuleType.REVPH, 0);
    private final Solenoid m_Solenoid1 = new Solenoid(PneumaticsModuleType.REVPH, 1);
    private final Solenoid m_Solenoid2 = new Solenoid(PneumaticsModuleType.REVPH, 2);
    private final Solenoid m_Solenoid3 = new Solenoid(PneumaticsModuleType.REVPH, 3);
    private final Solenoid m_Solenoid4 = new Solenoid(PneumaticsModuleType.REVPH, 4);
    public PneumaticsSubsystem(){
        m_Solenoid0.set(true);
        m_Solenoid1.set(true);
        m_Solenoid2.set(true);
        m_Solenoid3.set(true);
        m_Solenoid4.set(true);
    }
    public void setSolenoid(boolean open){
        m_Solenoid0.set(open);
        m_Solenoid1.set(open);
        m_Solenoid2.set(open);
        m_Solenoid3.set(open);
        m_Solenoid4.set(open);
    }
}
