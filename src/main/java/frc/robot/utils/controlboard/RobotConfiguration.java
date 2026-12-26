package frc.robot.utils.controlboard;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.utils.Enums.EndEffectorState;
import java.util.List;

/**
 * Immutable set of target poses, arm/wrist setpoints, and end-effector actions
 * for a single Control Board scoring, intaking, or climbing sequence.
 */
public record RobotConfiguration(
    List<Pose2d> pathPoses,
    double finalArmAngle,
    double travelArmAngle,
    double finalWristAngle,
    double travelWristAngle,
    EndEffectorState startEndEffectorState,
    EndEffectorState finalEndEffectorState
) {}
