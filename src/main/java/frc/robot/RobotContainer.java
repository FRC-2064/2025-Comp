// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.BasicCommands;
import frc.robot.commands.BasicCommands.ArmCommands;
import frc.robot.commands.BasicCommands.ClimbCommands;
import frc.robot.commands.BasicCommands.EndEffectorCommands;
import frc.robot.subsystems.RobotSubsystem;
import frc.robot.subsystems.arm.ArmSubsystem;
import frc.robot.subsystems.arm.ClimbSubsystem;
import frc.robot.subsystems.arm.EndEffectorSubsystem;
import frc.robot.subsystems.arm.WristSubsystem;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.subsystems.drive.SwerveSubsystem.DriveState;
import frc.robot.subsystems.leds.LEDSubsystem;
import frc.robot.utils.Constants.OperatorConstants;
import java.io.File;
import swervelib.SwerveInputStream;

/**
 * Wires together all subsystems, PathPlanner named commands, autonomous chooser,
 * and Xbox controller bindings.
 */
public class RobotContainer {
    private static RobotContainer instance;

    private final CommandXboxController driverXbox = new CommandXboxController(0);

    // Subsystems
    private final ArmSubsystem arm = new ArmSubsystem();
    private final WristSubsystem wrist = new WristSubsystem();
    private final EndEffectorSubsystem endEffector = new EndEffectorSubsystem();
    private final ClimbSubsystem climb = new ClimbSubsystem();
    private final LEDSubsystem leds = new LEDSubsystem();
    private final SwerveSubsystem drivebase = new SwerveSubsystem(
        new File(Filesystem.getDeployDirectory(), "swerve")
    );
    private final RobotSubsystem robot = new RobotSubsystem(
        arm,
        climb,
        drivebase,
        endEffector,
        wrist
    );

    // Command groups
    private final BasicCommands commands = new BasicCommands(
        wrist,
        arm,
        endEffector,
        climb,
        leds,
        robot
    );
    private final ArmCommands armCmd = commands.armCmd;
    private final EndEffectorCommands eeCmd = commands.eeCmd;
    private final ClimbCommands climbCmd = commands.climbCmd;

    private final SendableChooser<Command> autoChooser;

    // Field-oriented swerve drive stream (scaled to 75% max speed)
    private final SwerveInputStream driveAngularVelocity = SwerveInputStream.of(
        drivebase.getSwerveDrive(),
        () -> driverXbox.getLeftY() * -1,
        () -> driverXbox.getLeftX() * -1
    )
        .withControllerRotationAxis(() -> -driverXbox.getRightX())
        .scaleTranslation(0.75)
        .scaleRotation(0.75)
        .deadband(OperatorConstants.DEADBAND)
        .allianceRelativeControl(true);

    private final Command driveFieldOrientedAngularVelocity = drivebase.driveFieldOriented(
        driveAngularVelocity
    );

    public RobotContainer() {
        instance = this;

        registerNamedCommands();

        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auto Chooser", autoChooser);

        configureBindings();
    }

    private void registerNamedCommands() {
        // Arm & wrist presets
        NamedCommands.registerCommand("FrontL1", armCmd.frontL1);
        NamedCommands.registerCommand("FrontL2", armCmd.frontL2);
        NamedCommands.registerCommand("BackL2", armCmd.backL2);
        NamedCommands.registerCommand("BackL3", armCmd.backL3);
        NamedCommands.registerCommand("FrontFeeder", armCmd.frontFeeder);
        NamedCommands.registerCommand("HighAlgae", armCmd.highAlgae);
        NamedCommands.registerCommand("LowAlgae", armCmd.lowAlgae);

        // End-effector actions
        NamedCommands.registerCommand("IntakeCoralFeeder", eeCmd.ppIntakeCoralFeeder);
        NamedCommands.registerCommand("OuttakeTrough", eeCmd.ppOuttakeTrough);
        NamedCommands.registerCommand("OuttakeLevel2Front", eeCmd.ppOuttakeLevel2Front);
        NamedCommands.registerCommand("OuttakeLevel2Back", eeCmd.ppOuttakeLevel2Back);
        NamedCommands.registerCommand("OuttakeLevel3Back", eeCmd.ppOuttakeLevel3);
        NamedCommands.registerCommand("AlgaeRemovalHigh", eeCmd.ppRemoveHighAlgae);
        NamedCommands.registerCommand("AlgaeRemovalLow", eeCmd.ppRemoveLowAlgae);
    }

    private void configureBindings() {
        // Game piece manipulation (uses current Control Board target)
        driverXbox.leftTrigger().whileTrue(eeCmd.controlBoardEEOuttake);
        driverXbox.rightTrigger().whileTrue(eeCmd.controlBoardEEIntake);

        // Automated positioning and arm presets
        driverXbox.b().onTrue(new InstantCommand(robot::goToFeeder));
        driverXbox.a().onTrue(new InstantCommand(robot::goToScore));
        driverXbox.y().onTrue(new InstantCommand(robot::armToScore));
        driverXbox.x().onTrue(armCmd.frontFeeder);

        // Climb & manual arm controls
        driverXbox.povDown().onTrue(armCmd.backL2);
        driverXbox.povUp().onTrue(armCmd.climbUp);
        driverXbox.povRight().whileTrue(climbCmd.winchIn);
        driverXbox.povLeft().onTrue(climbCmd.toggleClamp);

        // Utility controls
        driverXbox.start().onTrue(new InstantCommand(drivebase::zeroGyro));
        driverXbox.back().onTrue(armCmd.toggleArmBrake);

        // Default field-oriented drive
        drivebase.setDefaultCommand(driveFieldOrientedAngularVelocity);

        // Cancel on-the-fly pathfinding immediately when driver touches the sticks
        new Trigger(RobotContainer::isDriverInputDetected).onTrue(
            new InstantCommand(() -> drivebase.setState(DriveState.USER_CONTROLLED), drivebase)
        );
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }

    public static boolean isDriverInputDetected() {
        return instance != null && (
            Math.abs(instance.driverXbox.getLeftY()) > OperatorConstants.DEADBAND
                || Math.abs(instance.driverXbox.getLeftX()) > OperatorConstants.DEADBAND
                || Math.abs(instance.driverXbox.getRightX()) > OperatorConstants.DEADBAND
        );
    }
}
