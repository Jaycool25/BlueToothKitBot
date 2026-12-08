// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.subsystems.Hopper;
import frc.robot.subsystems.HopperTwo;
import frc.robot.subsystems.Belt;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;

    private final RobotContainer m_robotContainer;
    private static Hopper hopper;
    private static HopperTwo hopperTwo;
    private static Belt belt;
    private static Intake intake;
    private static Shooter shooter;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        m_robotContainer = new RobotContainer();

        hopper = new Hopper();
        hopperTwo = new HopperTwo();
        belt = new Belt();
        intake = new Intake();
        shooter = new Shooter();
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run(); 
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

    public static Hopper getHopper() {
    if (hopper == null) {
        hopper = new Hopper();
    } return hopper; }

    public static HopperTwo getHopperTwo() {
    if (hopperTwo == null) {
        hopperTwo = new HopperTwo();
    } return hopperTwo; }
        

    public static Belt getBelt() {
    if (belt == null) {
        belt = new Belt();
    } return belt; }

    public static Intake getIntake() {
    if (intake == null) {
        intake = new Intake();
    } return intake; }

    public static Shooter getShooter() {
    if (shooter == null) {
        shooter = new Shooter();
    } return shooter; }
}