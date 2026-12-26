package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meter;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.utils.Constants;
import frc.robot.utils.Constants.Limelight1Constants;
import frc.robot.utils.Constants.Limelight2Constants;
import frc.robot.utils.Constants.Limelight3Constants;
import frc.robot.utils.LimelightHelpers;
import java.io.File;
import java.util.List;
import java.util.function.Supplier;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

/**
 * YAGSL-based swerve drivetrain with triple-Limelight MegaTag 2 vision fusion
 * and PathPlanner autonomous / on-the-fly pathfinding.
 */
public class SwerveSubsystem extends SubsystemBase {
    private static final double FIELD_LENGTH_METERS = Units.inchesToMeters(649);
    private static final double FIELD_WIDTH_METERS = Units.inchesToMeters(319);

    public enum DriveState {
        PATHFINDING,
        FOLLOWING_PATH,
        USER_CONTROLLED
    }

    private final SwerveDrive swerveDrive;
    private DriveState driveState = DriveState.USER_CONTROLLED;
    private Pose2d otfStartPose;
    private Pose2d otfEndPose;

    public SwerveSubsystem(File directory) {
        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;

        try {
            swerveDrive = new SwerveParser(directory).createSwerveDrive(
                Constants.MAX_SPEED,
                new Pose2d(
                    new Translation2d(Meter.of(1), Meter.of(2)),
                    Rotation2d.fromDegrees(0)
                )
            );
        } catch (Exception e) {
            throw new RuntimeException("Failed to initialize YAGSL SwerveDrive", e);
        }

        swerveDrive.setHeadingCorrection(true);
        swerveDrive.setCosineCompensator(false);
        swerveDrive.setAngularVelocityCompensation(true, true, 0.1);
        swerveDrive.setModuleEncoderAutoSynchronize(true, 1);
        swerveDrive.stopOdometryThread();

        configureLimelights();
        setupPathPlanner();
    }

    private void configureLimelights() {
        LimelightHelpers.setCameraPose_RobotSpace(
            Limelight1Constants.LIMELIGHT_NAME,
            Limelight1Constants.FORWARD_OFFSET,
            Limelight1Constants.SIDE_OFFSET,
            Limelight1Constants.HEIGHT_OFFSET,
            Limelight1Constants.ROLL_OFFSET,
            Limelight1Constants.PITCH_OFFSET,
            Limelight1Constants.YAW_OFFSET
        );

        LimelightHelpers.setCameraPose_RobotSpace(
            Limelight2Constants.LIMELIGHT_NAME,
            Limelight2Constants.FORWARD_OFFSET,
            Limelight2Constants.SIDE_OFFSET,
            Limelight2Constants.HEIGHT_OFFSET,
            Limelight2Constants.ROLL_OFFSET,
            Limelight2Constants.PITCH_OFFSET,
            Limelight2Constants.YAW_OFFSET
        );

        LimelightHelpers.setCameraPose_RobotSpace(
            Limelight3Constants.LIMELIGHT_NAME,
            Limelight3Constants.FORWARD_OFFSET,
            Limelight3Constants.SIDE_OFFSET,
            Limelight3Constants.HEIGHT_OFFSET,
            Limelight3Constants.ROLL_OFFSET,
            Limelight3Constants.PITCH_OFFSET,
            Limelight3Constants.YAW_OFFSET
        );
    }

    @Override
    public void periodic() {
        SmartDashboard.putString("Logging/Drive/State", driveState.toString());
        SmartDashboard.putNumber("Logging/Drive/Heading", getHeading().getDegrees());

        manageDriveState();

        swerveDrive.updateOdometry();
        swerveDrive.setVisionMeasurementStdDevs(VecBuilder.fill(0.5, 0.5, 9999999));

        if (Robot.isReal()) {
            double headingDegrees = swerveDrive.getOdometryHeading().getDegrees();
            updateLimelightVision(Limelight1Constants.LIMELIGHT_NAME, headingDegrees);
            updateLimelightVision(Limelight2Constants.LIMELIGHT_NAME, headingDegrees);
            updateLimelightVision(Limelight3Constants.LIMELIGHT_NAME, headingDegrees);
        }
    }

    private void updateLimelightVision(String limelightName, double headingDegrees) {
        LimelightHelpers.SetRobotOrientation(limelightName, headingDegrees, 0, 0, 0, 0, 0);
        LimelightHelpers.PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(
            limelightName
        );
        if (mt2 != null && mt2.tagCount != 0) {
            swerveDrive.addVisionMeasurement(mt2.pose, mt2.timestampSeconds);
        }
    }

    private void setupPathPlanner() {
        try {
            RobotConfig config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                this::getPose,
                this::resetOdometry,
                this::getRobotVelocity,
                (speedsRobotRelative, moduleFeedForwards) -> swerveDrive.setChassisSpeeds(speedsRobotRelative),
                new PPHolonomicDriveController(
                    new PIDConstants(3.0, 0.0, 0.0),
                    new PIDConstants(2.0, 0.0, 0.0)
                ),
                config,
                this::isRedAlliance,
                this
            );
        } catch (Exception e) {
            DriverStation.reportError("Failed to configure PathPlanner AutoBuilder", e.getStackTrace());
        }
    }

    public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
        return run(() -> swerveDrive.driveFieldOriented(velocity.get()));
    }

    public void resetOdometry(Pose2d initialHolonomicPose) {
        swerveDrive.resetOdometry(initialHolonomicPose);
    }

    public Pose2d getPose() {
        return swerveDrive.getPose();
    }

    public Rotation2d getHeading() {
        return getPose().getRotation();
    }

    public ChassisSpeeds getRobotVelocity() {
        return swerveDrive.getRobotVelocity();
    }

    public void zeroGyro() {
        swerveDrive.zeroGyro();
    }

    public SwerveDrive getSwerveDrive() {
        return swerveDrive;
    }

    public Command pathfindToPath(PathPlannerPath currPath) {
        PathConstraints constraints = new PathConstraints(
            swerveDrive.getMaximumChassisVelocity() * 0.4,
            4.0,
            swerveDrive.getMaximumChassisAngularVelocity(),
            Units.degreesToRadians(720)
        );
        return AutoBuilder.pathfindThenFollowPath(currPath, constraints);
    }

    public Command pathfindToOTFPath(List<Pose2d> pathPoses) {
        if (pathPoses == null || pathPoses.size() < 2) {
            return Commands.none();
        }
        driveState = DriveState.PATHFINDING;
        otfStartPose = pathPoses.get(0);
        otfEndPose = pathPoses.get(pathPoses.size() - 1);

        List<Waypoint> waypoints = PathPlannerPath.waypointsFromPoses(pathPoses);
        PathConstraints constraints = new PathConstraints(
            swerveDrive.getMaximumChassisVelocity() * 0.25,
            0.5,
            swerveDrive.getMaximumChassisAngularVelocity(),
            Units.degreesToRadians(720)
        );

        PathPlannerPath generatedPath = new PathPlannerPath(
            waypoints,
            constraints,
            null,
            new GoalEndState(0.0, otfEndPose.getRotation())
        );

        if (isRedAlliance()) {
            generatedPath = generatedPath.flipPath();
        }
        return pathfindToPath(generatedPath);
    }

    private void manageDriveState() {
        switch (driveState) {
            case PATHFINDING:
                checkPathfindingProgress();
                break;
            case FOLLOWING_PATH:
                checkPathFollowingProgress();
                break;
            case USER_CONTROLLED:
            default:
                break;
        }
    }

    private boolean isRedAlliance() {
        return DriverStation.getAlliance()
            .map(alliance -> alliance == DriverStation.Alliance.Red)
            .orElse(false);
    }

    /**
     * Converts a field pose into blue-origin coordinates when on the Red alliance.
     */
    private Pose2d getAllianceRelativePose() {
        Pose2d currentPose = getPose();
        if (!isRedAlliance()) {
            return currentPose;
        }
        return new Pose2d(
            FIELD_LENGTH_METERS - currentPose.getX(),
            FIELD_WIDTH_METERS - currentPose.getY(),
            currentPose.getRotation().rotateBy(Rotation2d.kPi)
        );
    }

    private void checkPathfindingProgress() {
        if (otfStartPose == null) {
            return;
        }
        Pose2d currentPose = getAllianceRelativePose();
        double positionError = currentPose.getTranslation().getDistance(otfStartPose.getTranslation());
        SmartDashboard.putNumber("Logging/Drive/PositionError", positionError);

        if (positionError < Constants.DRIVESTATE_ALLOWED_ERROR) {
            driveState = DriveState.FOLLOWING_PATH;
        }
    }

    private void checkPathFollowingProgress() {
        if (otfEndPose == null) {
            return;
        }
        Pose2d currentPose = getAllianceRelativePose();
        double positionError = currentPose.getTranslation().getDistance(otfEndPose.getTranslation());

        if (positionError < Constants.DRIVESTATE_ALLOWED_ERROR) {
            driveState = DriveState.USER_CONTROLLED;
        }
    }

    public void setState(DriveState state) {
        driveState = state;
    }

    public DriveState getDriveState() {
        return driveState;
    }
}
