package frc.robot.subsystems.arm;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utils.Constants.ArmConstants;
import frc.robot.utils.Enums.ArmState;

/**
 * Dual-Kraken X60 pivoting arm with a fused CANcoder and Motion Magic position control.
 */
public class ArmSubsystem extends SubsystemBase {
    private final TalonFX leader = new TalonFX(ArmConstants.ARM_LEADER_ID);
    private final TalonFX follower = new TalonFX(ArmConstants.ARM_FOLLOWER_ID);
    // Magnet offset and discontinuity point are persisted on the CANcoder via Phoenix Tuner X.
    private final CANcoder encoder = new CANcoder(ArmConstants.ARM_ENCODER_ID);

    private final MotionMagicVoltage armControl = new MotionMagicVoltage(0.0);

    private double armTarget;
    private double armAngle;
    private ArmState state = ArmState.STATIONARY;
    private NeutralModeValue neutralMode = NeutralModeValue.Brake;

    public ArmSubsystem() {
        TalonFXConfiguration followerConfig = new TalonFXConfiguration();
        followerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        follower.getConfigurator().apply(followerConfig);
        follower.setControl(new Follower(ArmConstants.ARM_LEADER_ID, true));

        TalonFXConfiguration leaderConfig = new TalonFXConfiguration();
        var slot0 = leaderConfig.Slot0;
        slot0.kP = 80;
        slot0.kI = 0;
        slot0.kD = 0.1;
        slot0.kS = 0.25;
        slot0.kV = 0.12;
        slot0.kA = 0.01;
        slot0.GravityType = GravityTypeValue.Arm_Cosine;
        slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        var motionMagic = leaderConfig.MotionMagic;
        motionMagic.MotionMagicCruiseVelocity = 80;
        motionMagic.MotionMagicAcceleration = 160;
        motionMagic.MotionMagicJerk = 500;

        leaderConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        leaderConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        leaderConfig.Feedback
            .withRotorToSensorRatio(ArmConstants.ARM_GEAR_RATIO)
            .withFusedCANcoder(encoder);

        leader.getConfigurator().apply(leaderConfig);
    }

    @Override
    public void periodic() {
        armAngle = (leader.getPosition().getValueAsDouble() + 0.5) * 360.0;

        state = Math.abs(armAngle - armTarget) < ArmConstants.ALLOWED_ERROR_DEGREES
            ? ArmState.STATIONARY
            : ArmState.MOVING;

        SmartDashboard.putString("Logging/Arm/State", state.toString());
        SmartDashboard.putNumber("Logging/Arm/Angle", armAngle);
    }

    public double getArmAngle() {
        return armAngle;
    }

    public ArmState getState() {
        return state;
    }

    public double getTargetArmAngle() {
        return armTarget;
    }

    public void setTargetAngle(double angle) {
        double clampedAngle = Math.max(angle, ArmConstants.ARM_MIN_TARGET_ANGLE);
        double positionTarget = (clampedAngle / 360.0) - 0.5; // [-0.5, 0.5] rotations
        armTarget = clampedAngle;
        leader.setControl(armControl.withPosition(positionTarget));
    }

    public void toggleArmBrake() {
        neutralMode = neutralMode == NeutralModeValue.Brake
            ? NeutralModeValue.Coast
            : NeutralModeValue.Brake;
        leader.setNeutralMode(neutralMode);
        follower.setNeutralMode(neutralMode);
    }
}
