package frc.robot.subsystems.arm;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utils.Constants.WristConstants;
import frc.robot.utils.Enums.WristState;

/**
 * Single-Kraken wrist pivot with a fused CANcoder and Motion Magic position control.
 */
public class WristSubsystem extends SubsystemBase {
    private final TalonFX wrist = new TalonFX(WristConstants.WRIST_ID);
    // Magnet offset and discontinuity point are persisted on the CANcoder via Phoenix Tuner X.
    private final CANcoder encoder = new CANcoder(WristConstants.WRIST_ENCODER_ID);

    private final MotionMagicVoltage wristControl = new MotionMagicVoltage(0.0);

    private double wristAngle;
    private double wristTarget;
    private WristState state = WristState.STATIONARY;
    private NeutralModeValue neutralMode = NeutralModeValue.Brake;

    public WristSubsystem() {
        TalonFXConfiguration wristConfig = new TalonFXConfiguration();
        var slot0 = wristConfig.Slot0;
        slot0.kP = 80;
        slot0.kD = 0.0;
        slot0.kS = 0.15;
        slot0.kV = 0.65;
        slot0.kA = 0.03;
        slot0.kG = 0.4;
        slot0.GravityType = GravityTypeValue.Arm_Cosine;

        var motionMagic = wristConfig.MotionMagic;
        motionMagic.MotionMagicCruiseVelocity = 5;
        motionMagic.MotionMagicAcceleration = 4;

        wristConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        wristConfig.Feedback
            .withRotorToSensorRatio(WristConstants.WRIST_GEAR_RATIO)
            .withFusedCANcoder(encoder);

        wrist.getConfigurator().apply(wristConfig);
    }

    @Override
    public void periodic() {
        wristAngle = (wrist.getPosition().getValueAsDouble() + 0.5) * 360.0;

        state = Math.abs(wristAngle - wristTarget) < WristConstants.ALLOWED_ERROR_DEGREES
            ? WristState.STATIONARY
            : WristState.MOVING;

        SmartDashboard.putString("Logging/Wrist/State", state.toString());
        SmartDashboard.putNumber("Logging/Wrist/Angle", wristAngle);
    }

    public double getWristAngle() {
        return wristAngle;
    }

    public WristState getState() {
        return state;
    }

    public double getTargetWristAngle() {
        return wristTarget;
    }

    public void setTargetAngle(double angle) {
        double positionTarget = (angle / 360.0) - 0.5; // [-0.5, 0.5] rotations
        wristTarget = angle;
        wrist.setControl(wristControl.withPosition(positionTarget));
    }

    public void toggleWristBrake() {
        neutralMode = neutralMode == NeutralModeValue.Brake
            ? NeutralModeValue.Coast
            : NeutralModeValue.Brake;
        wrist.setNeutralMode(neutralMode);
    }
}
