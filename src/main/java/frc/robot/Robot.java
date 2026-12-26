// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.commands.PathfindingCommand;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.utils.Constants.ControlBoardConstants;
import frc.robot.utils.Constants.Limelight1Constants;
import frc.robot.utils.Constants.Limelight2Constants;
import frc.robot.utils.Constants.Limelight3Constants;
import frc.robot.utils.LimelightHelpers;
import frc.robot.utils.controlboard.AutoPoster;
import frc.robot.utils.controlboard.ControlBoardHelpers;

/**
 * Main robot lifecycle class for Leviathon (FRC 2025 — REEFSCAPE).
 */
public class Robot extends TimedRobot {
    private static final int DISABLED_LIMELIGHT_THROTTLE = 800;

    private final RobotContainer robotContainer;
    private Command autonomousCommand;

    public Robot() {
        robotContainer = new RobotContainer();
        PathfindingCommand.warmupCommand().schedule();
        AutoPoster.postAutos();
    }

    @Override
    public void robotInit() {
        ControlBoardHelpers.setReefLocation(ControlBoardConstants.REEF_LOCATION_A);
        ControlBoardHelpers.setScoreLocation(ControlBoardConstants.SCORE_REEF);
        ControlBoardHelpers.setFeeder(ControlBoardConstants.FEEDER_LEFT);
        ControlBoardHelpers.setCage(ControlBoardConstants.CAGE_LEFT);
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
    }

    @Override
    public void disabledInit() {
        setLimelightThrottle(DISABLED_LIMELIGHT_THROTTLE);
    }

    @Override
    public void disabledExit() {
        setLimelightThrottle(0);
    }

    @Override
    public void autonomousInit() {
        autonomousCommand = robotContainer.getAutonomousCommand();
        if (autonomousCommand != null) {
            autonomousCommand.schedule();
        }
    }

    @Override
    public void teleopInit() {
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    private void setLimelightThrottle(int throttle) {
        LimelightHelpers.SetThrottle(Limelight1Constants.LIMELIGHT_NAME, throttle);
        LimelightHelpers.SetThrottle(Limelight2Constants.LIMELIGHT_NAME, throttle);
        LimelightHelpers.SetThrottle(Limelight3Constants.LIMELIGHT_NAME, throttle);
    }
}
