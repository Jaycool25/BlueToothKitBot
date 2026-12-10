// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

// Version: R3-04
package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot_BTK extends TimedRobot {
    public static final String CODE_VERSION = "R3-04";
    private static final String ROBOT_NAME = "BlueToothKitBot (BTK)";
    private static final String KEY_RESTORE_DEFAULTS = "System - Restore Defaults";

    private Command m_autonomousCommand;

    private final RobotContainer m_robotContainer;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot_BTK() {
        m_robotContainer = new RobotContainer();
        SmartDashboard.putString("System - Robot", ROBOT_NAME);
        SmartDashboard.putString("System - Code Version", CODE_VERSION);
        SmartDashboard.putBoolean(KEY_RESTORE_DEFAULTS, false);
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run();
        m_robotContainer.periodic();

        if (SmartDashboard.getBoolean(KEY_RESTORE_DEFAULTS, false)) {
            m_robotContainer.restoreDriveDefaults();
            m_robotContainer.restoreAutoDefaults();
            m_robotContainer.intakeRack.restoreDefaults();
            m_robotContainer.intakeRoller.restoreDefaults();
            SmartDashboard.putBoolean(KEY_RESTORE_DEFAULTS, false);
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
    public void teleopPeriodic() {}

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