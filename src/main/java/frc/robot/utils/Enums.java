package frc.robot.utils;

/**
 * Shared state enums for Leviathon's subsystems and superstructure.
 */
public final class Enums {
    private Enums() {}

    public enum ArmState {
        MOVING,
        STATIONARY
    }

    public enum WristState {
        MOVING,
        STATIONARY
    }

    public enum ClimbState {
        OPEN,
        CLOSED
    }

    public enum EndEffectorState {
        INTAKING_CORAL_GROUND,
        INTAKING_CORAL_FEEDER,
        OUTTAKING_TROUGH,
        OUTTAKING_LEVEL_2_FRONT,
        OUTTAKING_LEVEL_2_BACK,
        OUTTAKING_LEVEL_3,
        INTAKING_ALGAE,
        OUTTAKING_ALGAE,
        REMOVING_HIGH_ALGAE,
        REMOVING_LOW_ALGAE,
        STOPPED
    }

    public enum RobotState {
        IDLE,
        CLIMBING,
        TRAVELING,
        PATHING,
        FEEDER,
        SCORING
    }
}
