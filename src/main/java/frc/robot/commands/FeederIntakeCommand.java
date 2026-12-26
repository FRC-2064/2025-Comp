// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.arm.EndEffectorSubsystem;
import frc.robot.utils.Enums.EndEffectorState;

/**
 * Runs the end-effector intake until the CANrange sensor detects coral.
 */
public class FeederIntakeCommand extends Command {
    private final EndEffectorSubsystem endEffector;

    public FeederIntakeCommand(EndEffectorSubsystem endEffector) {
        this.endEffector = endEffector;
        addRequirements(endEffector);
    }

    @Override
    public void initialize() {
        endEffector.setState(EndEffectorState.INTAKING_CORAL_FEEDER);
    }

    @Override
    public void end(boolean interrupted) {
        endEffector.setState(EndEffectorState.STOPPED);
    }

    @Override
    public boolean isFinished() {
        return endEffector.hasCoral();
    }
}
