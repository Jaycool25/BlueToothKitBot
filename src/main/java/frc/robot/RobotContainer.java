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
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IntakeRack;
import frc.robot.subsystems.IntakeRoller;
import frc.robot.subsystems.IntakeRoller.RollerState;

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
    public final IntakeRack intakeRack = new IntakeRack();
    public final IntakeRoller intakeRoller = new IntakeRoller();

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
        // Rack-over-bumper intake extension (hold Left Bumper to extend, release to retract)
        driver.leftBumper()
            .onTrue(intakeRack.extendCommand())
            .onFalse(intakeRack.retractCommand());

        // Intake roller (Right Trigger = in, Right Bumper = out/unjam)
        driver.rightTrigger().whileTrue(intakeRoller.runCommand(RollerState.IN));
        driver.rightBumper().whileTrue(intakeRoller.runCommand(RollerState.OUT));
    }
    public Command getAutonomousCommand() {
        final var idle = new SwerveRequest.Idle();
        final var autoDrive = new SwerveRequest.FieldCentricFacingAngle()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
        autoDrive.HeadingController.setPID(5.0, 0.0, 0.0);
        autoDrive.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

        final double targetMeters = Units.feetToMeters(8.0); // 2.4384 m

        final Translation2d[] start = new Translation2d[1];
        final Rotation2d[] startHeading = new Rotation2d[1];

        return Commands.sequence(
            // Zero field-centric forward at start of auto
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            // Remember starting pose and heading
            drivetrain.runOnce(() -> {
                var pose = drivetrain.getState().Pose;
                start[0] = pose.getTranslation();
                startHeading[0] = pose.getRotation();
            }),
            // Drive forward 8 ft while holding heading (10 sec timeout)
            drivetrain.applyRequest(() ->
                autoDrive.withVelocityX(0.75)
                    .withVelocityY(0)
                    .withTargetDirection(startHeading[0])
            )
            .until(() -> drivetrain.getState().Pose.getTranslation().getDistance(start[0]) >= targetMeters)
            .withTimeout(10.0),
            // Idle for rest of auto
            drivetrain.applyRequest(() -> idle)
        );
    }
}
