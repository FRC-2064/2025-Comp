package frc.robot.utils.controlboard;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.utils.Constants.ArmConstants;
import frc.robot.utils.Constants.ControlBoardConstants;
import frc.robot.utils.Constants.OTFPaths;
import frc.robot.utils.Constants.WristConstants;
import frc.robot.utils.Enums.EndEffectorState;
import frc.robot.utils.controlboard.ReefLookup.AlgaeHeight;
import frc.robot.utils.controlboard.ReefLookup.AlgaePair;
import frc.robot.utils.controlboard.ReefLookup.HeadingResult;
import java.util.List;

/**
 * Resolves the current Control Board selection into a {@link RobotConfiguration}
 * containing on-the-fly path poses and mechanism setpoints.
 */
public final class RobotConfigProvider {
    private static final double APPROACH_OFFSET_METERS = 0.5;

    private RobotConfigProvider() {}

    /**
     * Returns the scoring or climbing configuration for the current Control Board selection.
     *
     * @param currHeading The current heading of the robot in degrees.
     * @return The resolved {@link RobotConfiguration}, or {@code null} if invalid.
     */
    public static RobotConfiguration getGameScoreConfiguration(double currHeading) {
        try {
            String scoreLocation = ControlBoardHelpers.getScoreLocation();

            if (scoreLocation.equals(ControlBoardConstants.SCORE_PROCESSOR)) {
                return createProcessorConfiguration();
            }

            if (scoreLocation.equals(ControlBoardConstants.SCORE_CAGE)) {
                return getCageConfiguration();
            }

            String reefLocation = ControlBoardHelpers.getReefLocation();
            int reefLevel = ControlBoardHelpers.getLevel();

            if (reefLocation.isEmpty()) {
                return null;
            }

            return switch (reefLevel) {
                case ControlBoardConstants.REEF_LEVEL_ALGAE ->
                    createAlgaeRemovalConfiguration(reefLocation);
                case ControlBoardConstants.REEF_LEVEL_TROUGH ->
                    createTroughScoringConfiguration(reefLocation);
                case ControlBoardConstants.REEF_LEVEL_2 ->
                    createLevel2ScoringConfiguration(reefLocation, currHeading);
                case ControlBoardConstants.REEF_LEVEL_3 ->
                    createLevel3ScoringConfiguration(reefLocation);
                default -> null;
            };
        } catch (Exception e) {
            DriverStation.reportError("Error in getGameScoreConfiguration", e.getStackTrace());
            return null;
        }
    }

    /**
     * Returns the feeder station configuration based on the Control Board selection.
     */
    public static RobotConfiguration getFeederConfiguration() {
        try {
            String feeder = ControlBoardHelpers.getFeeder();
            Pose2d endPose = feeder.equals(ControlBoardConstants.FEEDER_LEFT)
                ? OTFPaths.FEEDER_LOCATION_LEFT
                : OTFPaths.FEEDER_LOCATION_RIGHT;

            return new RobotConfiguration(
                computePathPoses(endPose, true),
                ArmConstants.ARM_FRONT_INTAKE_ANGLE,
                ArmConstants.ARM_HOME_ANGLE,
                WristConstants.WRIST_FRONT_INTAKE_ANGLE,
                WristConstants.WRIST_HOME_ANGLE,
                EndEffectorState.INTAKING_CORAL_FEEDER,
                EndEffectorState.OUTTAKING_TROUGH
            );
        } catch (Exception e) {
            DriverStation.reportError("Error in getFeederConfiguration", e.getStackTrace());
            return null;
        }
    }

    /**
     * Returns the barge cage climbing configuration based on the Control Board selection.
     */
    public static RobotConfiguration getCageConfiguration() {
        try {
            String cage = ControlBoardHelpers.getCage();
            Pose2d cagePose = switch (cage) {
                case ControlBoardConstants.CAGE_LEFT -> OTFPaths.CAGE_LEFT;
                case ControlBoardConstants.CAGE_CENTER -> OTFPaths.CAGE_CENTER;
                case ControlBoardConstants.CAGE_RIGHT -> OTFPaths.CAGE_RIGHT;
                default -> null;
            };

            if (cagePose == null) {
                return null;
            }

            return new RobotConfiguration(
                computePathPoses(cagePose, false),
                ArmConstants.ARM_CLIMB_DOWN_ANGLE,
                ArmConstants.ARM_CLIMB_DOWN_ANGLE,
                WristConstants.WRIST_CLIMB_ANGLE,
                WristConstants.WRIST_CLIMB_ANGLE,
                EndEffectorState.STOPPED,
                EndEffectorState.STOPPED
            );
        } catch (Exception e) {
            DriverStation.reportError("Error in getCageConfiguration", e.getStackTrace());
            return null;
        }
    }

    private static RobotConfiguration createProcessorConfiguration() {
        return new RobotConfiguration(
            computePathPoses(OTFPaths.PROCESSOR, true),
            ArmConstants.ARM_ALGAE_CARRY_ANGLE,
            ArmConstants.ARM_ALGAE_CARRY_ANGLE,
            WristConstants.WRIST_ALGAE_ANGLE,
            WristConstants.WRIST_ALGAE_ANGLE,
            EndEffectorState.INTAKING_ALGAE,
            EndEffectorState.OUTTAKING_ALGAE
        );
    }

    private static RobotConfiguration createAlgaeRemovalConfiguration(String reefLocation) {
        AlgaePair pair = ReefLookup.algaePoses.get(reefLocation);
        if (pair == null) {
            return null;
        }
        boolean isHighAlgae = pair.algaeHeight() == AlgaeHeight.HIGH;

        return new RobotConfiguration(
            computePathPoses(pair.endPose(), !isHighAlgae),
            isHighAlgae
                ? ArmConstants.ARM_HIGH_ALGAE_REMOVAL_ANGLE
                : ArmConstants.ARM_LOW_ALGAE_REMOVAL_ANGLE,
            ArmConstants.ARM_HOME_ANGLE,
            isHighAlgae
                ? WristConstants.WRIST_HIGH_ALGAE_REMOVAL_ANGLE
                : WristConstants.WRIST_LOW_ALGAE_REMOVAL_ANGLE,
            WristConstants.WRIST_HOME_ANGLE,
            isHighAlgae
                ? EndEffectorState.REMOVING_HIGH_ALGAE
                : EndEffectorState.REMOVING_LOW_ALGAE,
            isHighAlgae
                ? EndEffectorState.REMOVING_HIGH_ALGAE
                : EndEffectorState.REMOVING_LOW_ALGAE
        );
    }

    private static RobotConfiguration createTroughScoringConfiguration(String reefLocation) {
        Pose2d endPose = ReefLookup.coralPoses.get(reefLocation);
        if (endPose == null) {
            return null;
        }
        return new RobotConfiguration(
            computePathPoses(endPose, true),
            ArmConstants.ARM_TROUGH_FRONT_ANGLE,
            ArmConstants.ARM_HOME_ANGLE,
            WristConstants.WRIST_TROUGH_FRONT_ANGLE,
            WristConstants.WRIST_HOME_ANGLE,
            EndEffectorState.INTAKING_CORAL_GROUND,
            EndEffectorState.OUTTAKING_TROUGH
        );
    }

    private static RobotConfiguration createLevel2ScoringConfiguration(
        String reefLocation,
        double currHeading
    ) {
        Pose2d endPose = ReefLookup.coralPoses.get(reefLocation);
        if (endPose == null) {
            return null;
        }

        HeadingResult headingResult = getClosestHeading(
            currHeading,
            endPose.getRotation().getDegrees()
        );
        Pose2d adjustedPose = new Pose2d(
            endPose.getX(),
            endPose.getY(),
            Rotation2d.fromDegrees(headingResult.closestHeading())
        );

        SmartDashboard.putNumber("Logging/Heading/targetHeading", endPose.getRotation().getDegrees());

        return new RobotConfiguration(
            computePathPoses(adjustedPose, headingResult.usingFront()),
            headingResult.usingFront()
                ? ArmConstants.ARM_L2_FRONT_ANGLE
                : ArmConstants.ARM_L2_BACK_ANGLE,
            ArmConstants.ARM_HOME_ANGLE,
            headingResult.usingFront()
                ? WristConstants.WRIST_L2_FRONT_ANGLE
                : WristConstants.WRIST_L2_BACK_ANGLE,
            WristConstants.WRIST_HOME_ANGLE,
            EndEffectorState.INTAKING_CORAL_GROUND,
            headingResult.usingFront()
                ? EndEffectorState.OUTTAKING_LEVEL_2_FRONT
                : EndEffectorState.OUTTAKING_LEVEL_2_BACK
        );
    }

    private static RobotConfiguration createLevel3ScoringConfiguration(String reefLocation) {
        Pose2d endPose = ReefLookup.coralPoses.get(reefLocation);
        if (endPose == null) {
            return null;
        }

        Pose2d basePose = new Pose2d(
            endPose.getTranslation(),
            endPose.getRotation().rotateBy(Rotation2d.fromDegrees(180))
        );

        return new RobotConfiguration(
            computePathPoses(basePose, false),
            ArmConstants.ARM_L3_BACK_ANGLE,
            ArmConstants.ARM_HOME_ANGLE,
            WristConstants.WRIST_L3_BACK_ANGLE,
            WristConstants.WRIST_HOME_ANGLE,
            EndEffectorState.INTAKING_CORAL_GROUND,
            EndEffectorState.OUTTAKING_LEVEL_3
        );
    }

    /**
     * Generates a two-pose approach path ending at {@code endPose}, backed off by 0.5 m.
     */
    private static List<Pose2d> computePathPoses(Pose2d endPose, boolean isUsingFront) {
        double approachDistance = APPROACH_OFFSET_METERS * (isUsingFront ? -1.0 : 1.0);
        Translation2d offset = new Translation2d(approachDistance, 0).rotateBy(endPose.getRotation());

        Pose2d startApproachPose = new Pose2d(
            endPose.getX() + offset.getX(),
            endPose.getY() + offset.getY(),
            endPose.getRotation()
        );

        return List.of(startApproachPose, endPose);
    }

    /**
     * Chooses whichever heading (front or 180-degree back) is closer to the robot's current heading.
     */
    private static HeadingResult getClosestHeading(double currHeading, double targetHeading) {
        if (DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red) {
            currHeading += 180;
        }

        double inverseHeading = (targetHeading + 180) % 360;
        currHeading = normalizeAngle(currHeading);
        targetHeading = normalizeAngle(targetHeading);
        inverseHeading = normalizeAngle(inverseHeading);

        double diffTarget = Math.abs(normalizeAngle(currHeading - targetHeading));
        double diffInverse = Math.abs(normalizeAngle(currHeading - inverseHeading));

        boolean usingFront = diffTarget <= diffInverse;
        double closestHeading = usingFront ? targetHeading : inverseHeading;

        return new HeadingResult(closestHeading, usingFront);
    }

    private static double normalizeAngle(double angle) {
        angle = ((angle % 360) + 360) % 360;
        return (angle >= 180) ? angle - 360 : angle;
    }
}
