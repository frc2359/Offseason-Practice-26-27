// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.Elevator;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;

import java.lang.Math;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;

    Field2d m_field = new Field2d();
    
    private final RobotContainer m_robotContainer;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    private final boolean kUseLimelight = false;

    public Robot() {
        m_robotContainer = new RobotContainer();
        SmartDashboard.putData("Field", m_field);
        SmartDashboard.putBoolean("PID Control", RobotContainer.moveToTarget);
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run();

        
        m_field.setRobotPose(RobotContainer.drivetrain.getState().Pose);
        SmartDashboard.putBoolean("PID Control", RobotContainer.moveToTarget);

        /*
         * This example of adding Limelight is very simple and may not be sufficient for on-field use.
         * Users typically need to provide a standard deviation that scales with the distance to target
         * and changes with number of tags available.
         *
         * This example is sufficient to show that vision integration is possible, though exact implementation
         * of how to use vision should be tuned per-robot and to the team's specification.
         */
        if (kUseLimelight) {
            var driveState = m_robotContainer.drivetrain.getState();
            double headingDeg = driveState.Pose.getRotation().getDegrees();
            double omegaRps = Units.radiansToRotations(driveState.Speeds.omegaRadiansPerSecond);

            LimelightHelpers.SetRobotOrientation("limelight", headingDeg, 0, 0, 0, 0, 0);
            var llMeasurement = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight");
            if (llMeasurement != null && llMeasurement.tagCount > 0 && Math.abs(omegaRps) < 2.0) {
                m_robotContainer.drivetrain.addVisionMeasurement(llMeasurement.pose, llMeasurement.timestampSeconds);
            }
        }
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopPeriodic() {

      if(RobotContainer.operator.b().getAsBoolean()) {
        RobotContainer.targetPose = new Pose2d(1.5, 1.5, Rotation2d.kZero);
      } else if(RobotContainer.operator.x().getAsBoolean()) {
        RobotContainer.targetPose = new Pose2d(-1, 1, Rotation2d.kCCW_Pi_2);
      } else if(RobotContainer.operator.y().getAsBoolean()) {
        RobotContainer.targetPose = new Pose2d(1, -1.5, Rotation2d.kCW_Pi_2);
      } else if(RobotContainer.operator.getRightTriggerAxis() > 0.5) {
        RobotContainer.targetPose = new Pose2d(0, 0, Rotation2d.kZero);
      }

      if (m_robotContainer.operator.getHID().getRightBumperButton()) {
        Elevator.intake();
      } else if(m_robotContainer.operator.getHID().getLeftBumperButton()) {
        Elevator.outtake();
      } else {
        Elevator.stop(); 
      }
      }

    



    @Override
    public void teleopExit() {}
    
    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationPeriodic() {}
}
