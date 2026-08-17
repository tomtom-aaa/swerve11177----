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