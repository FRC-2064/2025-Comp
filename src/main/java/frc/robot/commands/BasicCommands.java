package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.RobotSubsystem;
import frc.robot.subsystems.arm.ArmSubsystem;
import frc.robot.subsystems.arm.ClimbSubsystem;
import frc.robot.subsystems.arm.EndEffectorSubsystem;
import frc.robot.subsystems.arm.WristSubsystem;
import frc.robot.subsystems.leds.LEDSubsystem;
import frc.robot.utils.Constants.ArmConstants;
import frc.robot.utils.Constants.EndEffectorConstants;
import frc.robot.utils.Constants.WristConstants;
import frc.robot.utils.Enums.EndEffectorState;

/**
 * Factory container for commonly used teleop and PathPlanner autonomous commands.
 */
public class BasicCommands {
    private final WristSubsystem wrist;
    private final ArmSubsystem arm;
    private final EndEffectorSubsystem endEffector;
    private final ClimbSubsystem climb;
    private final LEDSubsystem leds;
    private final RobotSubsystem robot;

    public final ArmCommands armCmd;
    public final EndEffectorCommands eeCmd;
    public final ClimbCommands climbCmd;

    public BasicCommands(
        WristSubsystem wrist,
        ArmSubsystem arm,
        EndEffectorSubsystem endEffector,
        ClimbSubsystem climb,
        LEDSubsystem leds,
        RobotSubsystem robot
    ) {
        this.wrist = wrist;
        this.arm = arm;
        this.endEffector = endEffector;
        this.climb = climb;
        this.leds = leds;
        this.robot = robot;

        this.armCmd = new ArmCommands();
        this.eeCmd = new EndEffectorCommands();
        this.climbCmd = new ClimbCommands();
    }

    public class ArmCommands {
        public final Command frontFeeder = new InstantCommand(robot::armToFeeder);

        public final Command frontL1 = new InstantCommand(() -> {
            arm.setTargetAngle(ArmConstants.ARM_TROUGH_FRONT_ANGLE);
            wrist.setTargetAngle(WristConstants.WRIST_TROUGH_FRONT_ANGLE);
        });

        public final Command frontL2 = new InstantCommand(() -> {
            arm.setTargetAngle(ArmConstants.ARM_L2_FRONT_ANGLE);
            wrist.setTargetAngle(WristConstants.WRIST_L2_FRONT_ANGLE);
        });

        public final Command backL2 = new InstantCommand(() -> {
            arm.setTargetAngle(ArmConstants.ARM_L2_BACK_ANGLE);
            wrist.setTargetAngle(WristConstants.WRIST_L2_BACK_ANGLE);
        });

        public final Command backL3 = new InstantCommand(() -> {
            arm.setTargetAngle(ArmConstants.ARM_L3_BACK_ANGLE);
            wrist.setTargetAngle(WristConstants.WRIST_L3_BACK_ANGLE);
        });

        public final Command lowAlgae = new InstantCommand(() -> {
            arm.setTargetAngle(ArmConstants.ARM_LOW_ALGAE_REMOVAL_ANGLE);
            wrist.setTargetAngle(WristConstants.WRIST_LOW_ALGAE_REMOVAL_ANGLE);
        });

        public final Command highAlgae = new InstantCommand(() -> {
            arm.setTargetAngle(ArmConstants.ARM_HIGH_ALGAE_REMOVAL_ANGLE);
            wrist.setTargetAngle(WristConstants.WRIST_HIGH_ALGAE_REMOVAL_ANGLE);
        });

        public final Command climbUp = new InstantCommand(() -> {
            arm.setTargetAngle(ArmConstants.ARM_CLIMB_UP_ANGLE);
            wrist.setTargetAngle(WristConstants.WRIST_CLIMB_ANGLE);
        });

        public final Command toggleArmBrake = new InstantCommand(() -> {
            arm.toggleArmBrake();
            wrist.toggleWristBrake();
        });
    }

    public class EndEffectorCommands {
        // PathPlanner autonomous commands
        public final Command ppOuttakeTrough = timedOuttake(
            EndEffectorConstants.EE_TROUGH_WAIT_TIME,
            EndEffectorState.OUTTAKING_TROUGH,
            EndEffectorConstants.EE_TROUGH_OUTTAKE_TIME
        );

        public final Command ppOuttakeLevel2Front = timedOuttake(
            EndEffectorConstants.EE_LEVEL_2_WAIT_TIME,
            EndEffectorState.OUTTAKING_LEVEL_2_FRONT,
            EndEffectorConstants.EE_LEVEL_2_OUTTAKE_TIME
        );

        public final Command ppOuttakeLevel2Back = timedOuttake(
            EndEffectorConstants.EE_LEVEL_2_WAIT_TIME,
            EndEffectorState.OUTTAKING_LEVEL_2_BACK,
            EndEffectorConstants.EE_LEVEL_2_OUTTAKE_TIME
        );

        public final Command ppOuttakeLevel3 = timedOuttake(
            EndEffectorConstants.EE_LEVEL_3_WAIT_TIME,
            EndEffectorState.OUTTAKING_LEVEL_3,
            EndEffectorConstants.EE_LEVEL_3_OUTTAKE_TIME
        );

        public final Command ppIntakeCoralFeeder = new FeederIntakeCommand(endEffector);

        public final Command ppRemoveHighAlgae = new SequentialCommandGroup(
            new InstantCommand(() -> endEffector.setState(EndEffectorState.REMOVING_HIGH_ALGAE)),
            new WaitCommand(EndEffectorConstants.EE_HIGH_ALGAE_REMOVAL_TIME),
            new InstantCommand(() -> endEffector.setState(EndEffectorState.STOPPED))
        );

        public final Command ppRemoveLowAlgae = new SequentialCommandGroup(
            new InstantCommand(() -> endEffector.setState(EndEffectorState.REMOVING_LOW_ALGAE)),
            new WaitCommand(EndEffectorConstants.EE_LOW_ALGAE_REMOVAL_TIME),
            new InstantCommand(() -> endEffector.setState(EndEffectorState.STOPPED))
        );

        // Teleop commands driven by Control Board configuration
        public final Command controlBoardEEIntake = new StartEndCommand(
            robot::runIntakeConfig,
            () -> endEffector.setState(EndEffectorState.STOPPED),
            robot,
            endEffector
        );

        public final Command controlBoardEEOuttake = new StartEndCommand(
            robot::runOuttakeConfig,
            () -> endEffector.setState(EndEffectorState.STOPPED),
            robot,
            endEffector
        );

        private Command timedOuttake(
            double settleDelaySeconds,
            EndEffectorState outtakeState,
            double runDurationSeconds
        ) {
            return new SequentialCommandGroup(
                new WaitCommand(settleDelaySeconds),
                new InstantCommand(() -> endEffector.setState(outtakeState)),
                new WaitCommand(runDurationSeconds),
                new InstantCommand(() -> endEffector.setState(EndEffectorState.STOPPED))
            );
        }
    }

    public class ClimbCommands {
        public final Command winchIn = new StartEndCommand(
            () -> {
                climb.winchIn();
                leds.climbed();
            },
            climb::winchStop,
            climb
        );

        public final Command toggleClamp = new InstantCommand(climb::toggleClamp);
    }
}
