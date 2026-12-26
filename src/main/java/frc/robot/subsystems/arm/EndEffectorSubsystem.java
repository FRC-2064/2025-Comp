package frc.robot.subsystems.arm;

import com.ctre.phoenix6.hardware.CANrange;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utils.Constants.EndEffectorConstants;
import frc.robot.utils.Enums.EndEffectorState;
import frc.robot.utils.controlboard.ControlBoardHelpers;
import java.util.EnumMap;

/**
 * Three-roller coral and algae manipulator with a CANrange time-of-flight coral sensor.
 */
public class EndEffectorSubsystem extends SubsystemBase {
    private final SparkMax top;
    private final SparkMax left;
    private final SparkMax right;
    private final CANrange tof;

    private final EnumMap<EndEffectorState, Runnable> stateActions = new EnumMap<>(EndEffectorState.class);
    private EndEffectorState state = EndEffectorState.STOPPED;
    private boolean hasCoral = false;

    public EndEffectorSubsystem() {
        tof = new CANrange(EndEffectorConstants.EE_CANRANGE_ID);

        stateActions.put(EndEffectorState.INTAKING_CORAL_GROUND, () -> setRollers(0.35, 0.2, 0.2));
        stateActions.put(EndEffectorState.INTAKING_CORAL_FEEDER, () -> setRollers(0.25, 0.25, 0.25));
        stateActions.put(EndEffectorState.OUTTAKING_TROUGH, () -> setRollers(1.0, 0.25, 0.25));
        stateActions.put(EndEffectorState.OUTTAKING_LEVEL_2_FRONT, () -> setRollers(0.75, 0.75, 0.75));
        stateActions.put(EndEffectorState.OUTTAKING_LEVEL_2_BACK, () -> setRollers(-0.75, -0.75, -0.75));
        stateActions.put(EndEffectorState.OUTTAKING_LEVEL_3, () -> setRollers(-0.75, -0.75, -0.75));
        stateActions.put(EndEffectorState.INTAKING_ALGAE, () -> setRollers(-0.5, 0.0, 0.0));
        stateActions.put(EndEffectorState.OUTTAKING_ALGAE, () -> setRollers(0.5, 0.0, 0.0));
        stateActions.put(EndEffectorState.REMOVING_HIGH_ALGAE, () -> setRollers(0.75, 0.0, 0.0));
        stateActions.put(EndEffectorState.REMOVING_LOW_ALGAE, () -> setRollers(-0.75, 0.0, 0.0));
        stateActions.put(EndEffectorState.STOPPED, () -> setRollers(0.0, 0.0, 0.0));

        top = new SparkMax(EndEffectorConstants.EE_TOP_ID, MotorType.kBrushless);
        left = new SparkMax(EndEffectorConstants.EE_LEFT_ID, MotorType.kBrushless);
        right = new SparkMax(EndEffectorConstants.EE_RIGHT_ID, MotorType.kBrushless);

        configureMotor(top, true);
        configureMotor(left, true);
        configureMotor(right, false);
    }

    private void configureMotor(SparkMax motor, boolean inverted) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.smartCurrentLimit(40).idleMode(IdleMode.kBrake).inverted(inverted);
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void periodic() {
        hasCoral = tof.getIsDetected().getValue();
        ControlBoardHelpers.setHasCoral(hasCoral);
        SmartDashboard.putString("Logging/EE/State", state.toString());

        if (hasCoral && state == EndEffectorState.INTAKING_CORAL_FEEDER) {
            setState(EndEffectorState.STOPPED);
        }
    }

    public boolean hasCoral() {
        return hasCoral;
    }

    public EndEffectorState getState() {
        return state;
    }

    public void setState(EndEffectorState newState) {
        if (state == newState) {
            return;
        }
        state = newState;
        Runnable action = stateActions.get(newState);
        if (action != null) {
            action.run();
        }
    }

    private void setRollers(double topSpeed, double leftSpeed, double rightSpeed) {
        top.set(topSpeed);
        left.set(leftSpeed);
        right.set(rightSpeed);
    }
}
