package frc.robot.subsystems;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.RobotContainer;
import frc.robot.subsystems.arm.ArmSubsystem;
import frc.robot.subsystems.arm.ClimbSubsystem;
import frc.robot.subsystems.arm.EndEffectorSubsystem;
import frc.robot.subsystems.arm.WristSubsystem;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.subsystems.drive.SwerveSubsystem.DriveState;
import frc.robot.utils.Constants.ArmConstants;
import frc.robot.utils.Enums.ArmState;
import frc.robot.utils.Enums.EndEffectorState;
import frc.robot.utils.Enums.RobotState;
import frc.robot.utils.Enums.WristState;
import frc.robot.utils.controlboard.ControlBoardHelpers;
import frc.robot.utils.controlboard.RobotConfigProvider;
import frc.robot.utils.controlboard.RobotConfiguration;

/**
 * Superstructure coordinator for Leviathon: synchronizes on-the-fly pathfinding,
 * arm/wrist motion, end-effector actions, and climbing based on Control Board targets.
 */
public class RobotSubsystem extends SubsystemBase {
    private final ArmSubsystem arm;
    private final ClimbSubsystem climb;
    private final SwerveSubsystem drivebase;
    private final EndEffectorSubsystem endEffector;
    private final WristSubsystem wrist;

    private RobotState robotState = RobotState.IDLE;
    private RobotState endRobotState = RobotState.IDLE;
    private RobotConfiguration config;
    private Command currentPathCommand;

    public RobotSubsystem(
        ArmSubsystem arm,
        ClimbSubsystem climb,
        SwerveSubsystem drivebase,
        EndEffectorSubsystem endEffector,
        WristSubsystem wrist
    ) {
        this.arm = arm;
        this.climb = climb;
        this.drivebase = drivebase;
        this.endEffector = endEffector;
        this.wrist = wrist;
    }

    @Override
    public void periodic() {
        ControlBoardHelpers.updateRobotStatus();

        switch (robotState) {
            case TRAVELING:
                arm.setTargetAngle(config.travelArmAngle());
                wrist.setTargetAngle(config.travelWristAngle());
                if (currentPathCommand == null || !currentPathCommand.isScheduled()) {
                    Command otfPath = drivebase.pathfindToOTFPath(config.pathPoses());
                    Command driverCancel = new WaitUntilCommand(RobotContainer::isDriverInputDetected);
                    currentPathCommand = new ParallelRaceGroup(otfPath, driverCancel)
                        .andThen(new InstantCommand(
                            () -> drivebase.setState(DriveState.USER_CONTROLLED),
                            drivebase
                        ));
                    currentPathCommand.schedule();
                }
                robotState = RobotState.PATHING;
                break;

            case PATHING:
                if (drivebase.getDriveState() == DriveState.FOLLOWING_PATH) {
                    arm.setTargetAngle(config.finalArmAngle());
                    wrist.setTargetAngle(config.finalWristAngle());
                    robotState = endRobotState;
                } else if (drivebase.getDriveState() == DriveState.USER_CONTROLLED) {
                    if (currentPathCommand != null) {
                        currentPathCommand.cancel();
                    }
                    robotState = RobotState.IDLE;
                }
                break;

            case FEEDER:
            case SCORING:
                if (drivebase.getDriveState() == DriveState.USER_CONTROLLED
                    && arm.getState() == ArmState.STATIONARY
                    && wrist.getState() == WristState.STATIONARY) {
                    EndEffectorState outtakeState = config.finalEndEffectorState();
                    new SequentialCommandGroup(
                        new InstantCommand(() -> endEffector.setState(outtakeState)),
                        new WaitCommand(0.5),
                        new InstantCommand(() -> endEffector.setState(EndEffectorState.STOPPED))
                    ).schedule();
                    robotState = RobotState.IDLE;
                }
                break;

            case CLIMBING:
            case IDLE:
            default:
                break;
        }
    }

    public void goToFeeder() {
        config = RobotConfigProvider.getFeederConfiguration();
        if (config == null) {
            return;
        }
        endRobotState = RobotState.FEEDER;
        robotState = RobotState.TRAVELING;
    }

    public void goToScore() {
        config = RobotConfigProvider.getGameScoreConfiguration(drivebase.getHeading().getDegrees());
        if (config == null) {
            return;
        }
        SmartDashboard.putString("Logging/Robot/EEConfig", config.finalEndEffectorState().toString());
        endRobotState = RobotState.SCORING;
        robotState = RobotState.TRAVELING;
    }

    public void armToScore() {
        robotState = RobotState.IDLE;
        config = RobotConfigProvider.getGameScoreConfiguration(drivebase.getHeading().getDegrees());
        if (config == null) {
            return;
        }
        if (config.finalArmAngle() == ArmConstants.ARM_CLIMB_DOWN_ANGLE
            && arm.getTargetArmAngle() == ArmConstants.ARM_CLIMB_DOWN_ANGLE) {
            climbSequence();
            return;
        }
        arm.setTargetAngle(config.finalArmAngle());
        wrist.setTargetAngle(config.finalWristAngle());
    }

    public void armToFeeder() {
        robotState = RobotState.IDLE;
        config = RobotConfigProvider.getFeederConfiguration();
        if (config == null) {
            return;
        }
        arm.setTargetAngle(config.finalArmAngle());
        wrist.setTargetAngle(config.finalWristAngle());
    }

    public RobotState getState() {
        return robotState;
    }

    public void setState(RobotState state) {
        robotState = state;
    }

    public void runIntakeConfig() {
        if (config == null) {
            endEffector.setState(EndEffectorState.OUTTAKING_TROUGH);
            return;
        }
        endEffector.setState(config.startEndEffectorState());
    }

    public void runOuttakeConfig() {
        if (config == null) {
            endEffector.setState(EndEffectorState.OUTTAKING_TROUGH);
            return;
        }
        endEffector.setState(config.finalEndEffectorState());
    }

    public void climbSequence() {
        new SequentialCommandGroup(
            new InstantCommand(() -> arm.setTargetAngle(ArmConstants.ARM_CLIMB_UP_ANGLE)),
            new WaitCommand(0.75),
            new InstantCommand(climb::toggleClamp),
            new WaitCommand(0.2),
            new InstantCommand(() -> arm.setTargetAngle(ArmConstants.ARM_CLIMB_DOWN_ANGLE)),
            new InstantCommand(() -> robotState = RobotState.CLIMBING)
        ).schedule();
    }
}
