// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.command.AimAtTagCommand;
import frc.robot.generated.TunerConstants;

import frc.robot.subsystems.CommandSwerveDrivetrain;


import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.IndexerSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.VisionAiming;
import frc.robot.subsystems.PasserSubsystem;

public class RobotContainer {
    private SendableChooser<Command> autoChooser;

    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); 
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); 
    
   
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);
    
    
    private final CommandXboxController joystick = new CommandXboxController(0);
    private final VisionAiming m_visionAiming = new VisionAiming();
   
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    

    public final IntakeSubsystem intake = IntakeSubsystem.getInstance();
    public final IndexerSubsystem indexer = IndexerSubsystem.getInstance();
    public final ShooterSubsystem shooter = ShooterSubsystem.getInstance();
    public final PasserSubsystem passer = PasserSubsystem.getInstance();
    

    public RobotContainer() {

    NamedCommands.registerCommand("Intake", intake.runIntakeCommand(3.75)); 
    NamedCommands.registerCommand("Shoot", shooter.shoot());
    NamedCommands.registerCommand("Index", indexer.runAutoIndexCommand());
    NamedCommands.registerCommand("passer", passer.runPasserCommand(MetersPerSecond.of(2.0))); 

        configureBindings();
    }

    private void configureBindings() {
        joystick.rightBumper().onTrue(
            Commands.either(
                intake.retractIntakeCommand(), 
                intake.deployIntakeCommand(),  
                intake::isDeployed             
            )
        );
       
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                drive.withVelocityX(joystick.getLeftY() * MaxSpeed)
                    .withVelocityY(joystick.getLeftX() * MaxSpeed)
                    .withRotationalRate(joystick.getRightX() * MaxAngularRate)
            )
        );

        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );
        /**
        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
        
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));
        
        
        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));
        */
        drivetrain.registerTelemetry(logger::telemeterize);

        
        joystick.rightTrigger().whileTrue(
            shooter.shoot().withTimeout(0.4)
                .andThen(
                    shooter.shoot()
                        .alongWith(intake.runIntakeCommand(0.6))
                        .alongWith(passer.runPasserCommand(MetersPerSecond.of(2.0)))
                        .alongWith(indexer.runAutoIndexCommand()) 
                )
        );
joystick.leftTrigger().whileTrue(
            new AimAtTagCommand(drivetrain, m_visionAiming)
        );


        joystick.leftBumper().whileTrue(
            intake.runIntakeCommand(0.6)
            .alongWith(passer.runPasserCommand(MetersPerSecond.of(-2.0)))
        );
    }

    public Command getAutonomousCommand() {
        final var idle = new SwerveRequest.Idle();
        return Commands.sequence(
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            drivetrain.applyRequest(() ->
                drive.withVelocityX(0.5)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            )
            .withTimeout(5.0),
            drivetrain.applyRequest(() -> idle)
        );
    }
}