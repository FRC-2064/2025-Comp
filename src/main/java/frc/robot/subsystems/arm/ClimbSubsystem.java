package frc.robot.subsystems.arm;

import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utils.Constants.ClampConstants;
import frc.robot.utils.Enums.ClimbState;
import frc.robot.utils.controlboard.ControlBoardHelpers;

/**
 * Deep-cage climber consisting of a closed-loop SparkMAX clamp and a SparkFlex winch.
 */
public class ClimbSubsystem extends SubsystemBase {
    private static final double ENDGAME_WINCH_ENABLE_SECONDS = 30.0;
    private static final double WINCH_IN_SPEED = -0.25;

    private final SparkMax clamp;
    private final SparkClosedLoopController clampController;
    private final SparkFlex winch;

    private ClimbState currentState = ClimbState.OPEN;

    public ClimbSubsystem() {
        clamp = new SparkMax(ClampConstants.CLAMP_ID, MotorType.kBrushless);
        winch = new SparkFlex(ClampConstants.WINCH_ID, MotorType.kBrushless);

        SparkMaxConfig clampConfig = new SparkMaxConfig();
        clampConfig
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(20)
            .closedLoop
            .pid(5, 0, 0)
            .positionWrappingEnabled(true)
            .positionWrappingInputRange(0, 1)
            .feedbackSensor(FeedbackSensor.kAbsoluteEncoder);
        clampConfig.absoluteEncoder.inverted(false);
        clamp.configure(clampConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        clampController = clamp.getClosedLoopController();

        SparkFlexConfig winchConfig = new SparkFlexConfig();
        winchConfig
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(20)
            .inverted(true);
        winch.configure(winchConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void periodic() {
        SmartDashboard.putString("Logging/Clamp/State", currentState.toString());
        SmartDashboard.putNumber("Logging/Clamp/ClampAngle", clamp.getAbsoluteEncoder().getPosition());
    }

    public ClimbState getState() {
        return currentState;
    }

    public void toggleClamp() {
        if (currentState == ClimbState.OPEN) {
            close();
        } else {
            open();
        }
    }

    private void open() {
        clampController.setReference(ClampConstants.CLAMP_OPEN_VAL, ControlType.kPosition);
        currentState = ClimbState.OPEN;
        ControlBoardHelpers.setClamped(false);
    }

    private void close() {
        clampController.setReference(ClampConstants.CLAMP_CLOSED_VAL, ControlType.kPosition);
        currentState = ClimbState.CLOSED;
        ControlBoardHelpers.setClamped(true);
    }

    /**
     * Winches the robot up during endgame (last 30 seconds of teleop, or when no FMS match timer is active).
     */
    public void winchIn() {
        if (DriverStation.getMatchTime() > ENDGAME_WINCH_ENABLE_SECONDS) {
            return;
        }
        winch.set(WINCH_IN_SPEED);
    }

    public void winchStop() {
        winch.set(0);
    }
}
