// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

import frc.robot.subsystems.Belt.BeltStates;
import frc.robot.subsystems.Shooter.ShooterStates;
import frc.robot.subsystems.Intake.IntakeStates;

public class RobotContainer {
    private double MaxSpeed = 0.85 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = 0.9 * RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController driver = new CommandXboxController(Constants.Controllers.DRIVER_PORT);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() -> {
                double rotationRate = -driver.getRightX() * MaxAngularRate; // Drive counterclockwise with negative X (left)
                // Debug: compare with Swerve/MeasuredOmegaDegPerSec (see Telemetry.publishSwerveDebug)
                SmartDashboard.putNumber("Swerve/RightStickX", driver.getRightX());
                SmartDashboard.putNumber("Swerve/CommandedOmegaDegPerSec", Math.toDegrees(rotationRate));
                return drive.withVelocityX(-driver.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-driver.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(rotationRate);
            })
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        // A/B mean something else in Test mode (see SwerveTestMode), so only use them outside Test.
        final var notTest = RobotModeTriggers.test().negate();
        driver.a().and(notTest).whileTrue(drivetrain.applyRequest(() -> brake));
        driver.b().and(notTest).whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-driver.getLeftY(), -driver.getLeftX()))
        ));

        // Swerve checks for Test mode (robot on blocks): see SwerveTestMode for the button list.
        SwerveTestMode.configure(driver, drivetrain);

        // Reset field-centric: point the robot away from the driver, press Start.
        // After this, stick forward = away from the driver no matter which way the robot faces.
        driver.start().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(logger::telemeterize);

        // Mechanism controls (driver)
        // Belt
        driver.rightBumper().onTrue(
            new InstantCommand(() -> Robot.getBelt().setBelt(BeltStates.IN), Robot.getBelt())
        ).onFalse(
            new InstantCommand(() -> Robot.getBelt().setBelt(BeltStates.OFF), Robot.getBelt())
        );

        /*Sorry, the autonomous mode "drifting" may not be fixed today depending on our priorities. 
        * If we get around to adding out robot attachments, I premade basic subsystem control, including the hopper:
            * -Hopper.java and HopperTwo.java are practically identical besides the motor ID and position values.
            * -This is in the case of using two hopper motors on each side of the robot.
            * -You can modularly add or remove the second hopper motor in here if needed. 
         * 
         * -This is prototypical, so please tweak motor IDs in Constant.java for all subsystems being used, as
         * well as position values for the motors, and keybinds. We are using a single CANBus, so simply remove the resistor, and
         * extend the wire to the other motors.
         */
        // Hopper
        driver.leftBumper().onTrue(
            Commands.parallel(
                new InstantCommand(() -> Robot.getHopper().extend(), Robot.getHopper()),
                new InstantCommand(() -> Robot.getHopperTwo().extend(), Robot.getHopperTwo())
            )
        ).onFalse(
            Commands.parallel(
                new InstantCommand(() -> Robot.getHopper().retract(), Robot.getHopper()),
                new InstantCommand(() -> Robot.getHopperTwo().retract(), Robot.getHopperTwo())
            )
        );

        // Intake
        driver.rightTrigger().whileTrue(
            new InstantCommand(() -> Robot.getIntake().setIntake(IntakeStates.IN), Robot.getIntake())
        ).onFalse(
            new InstantCommand(() -> Robot.getIntake().setIntake(IntakeStates.OFF), Robot.getIntake())
        );
        
        // Shooter
        driver.leftTrigger().whileTrue(
            new InstantCommand(() -> Robot.getShooter().setShooter(ShooterStates.IN), Robot.getShooter())
        ).onFalse(
            new InstantCommand(() -> Robot.getShooter().setShooter(ShooterStates.OFF), Robot.getShooter())
        );
    }
    public Command getAutonomousCommand() {
        final var idle = new SwerveRequest.Idle();
        final double targetMeters = Units.feetToMeters(6.04166); // 2.4384 m

        final Translation2d[] start = new Translation2d[1];

        return Commands.sequence(
            // field centric
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            // remember where we started
            drivetrain.runOnce(() -> start[0] = drivetrain.getState().Pose.getTranslation()),
            // drive forward 8 ft 10 sec timeout
            drivetrain.applyRequest(() ->
                drive.withVelocityX(0.5)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            )
            .until(() -> drivetrain.getState().Pose.getTranslation().getDistance(start[0]) >= targetMeters)
            .withTimeout(100.0),
            // idle for rest of auto
            drivetrain.applyRequest(() -> idle)
        );
    }
}
