package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IntakeRack;
import frc.robot.subsystems.IntakeRoller;
import frc.robot.subsystems.IntakeRoller.RollerState;

public class RobotContainer {
    private static final double MaxSpeed = 0.85 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private static final double MaxAngularRate = 0.9 * RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    // Controller mappings (raw button IDs matching ProjectUNK Switch/Xbox layout)
    private static final int BTN_DRIVE_MODE_HOLD = 1; // A (Xbox) / B (Switch): hold 1.0s to swap Field <-> Robot-Centric
    private static final int BTN_SPEED_CYCLE     = 3; // X (Xbox) / Y (Switch): cycle 100 -> 75 -> 50 -> 35%
    private static final double DRIVE_MODE_HOLD_SEC = 1.0;

    private static final String KEY_DRIVE_MAX_TURN_SPEED = "Drive - Max Turn Speed % (0-100, def 80)";
    private static final String KEY_DRIVE_CAP_INTAKE_OUT = "Drive - Cap (Intake Out) % (0-100, def 65)";
    private static final String PREF_DRIVE_MAX_TURN      = "Drive/MaxTurnSpeedPct";
    private static final String PREF_DRIVE_CAP_INTAKE    = "Drive/CapIntakeOutPct";
    private static final double DEFAULT_DRIVE_MAX_TURN   = 80.0;
    private static final double DEFAULT_DRIVE_CAP_INTAKE = 65.0;

    private static final String AUTO_DO_NOTHING = "Do Nothing";
    private static final String AUTO_DRIVE_8FT  = "Drive Forward 8 ft";

    private final SwerveRequest.FieldCentric fieldCentricDrive = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.RobotCentric robotCentricDrive = new SwerveRequest.RobotCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();

    private final Telemetry logger = new Telemetry(MaxSpeed);
    private final CommandXboxController driver = new CommandXboxController(Constants.Controllers.DRIVER_PORT);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    public final IntakeRack intakeRack = new IntakeRack();
    public final IntakeRoller intakeRoller = new IntakeRoller();

    private final SendableChooser<String> autoChooser = new SendableChooser<>();

    // Drive mode & speed state (Field-Centric default)
    private boolean isFieldCentric = true;
    private int driveSpeedPercent = 100;
    private double driveMaxTurnSpeedPct;
    private double driveCapIntakeOutPct;

    private final Timer driveModeHoldTimer = new Timer();
    private boolean driveModeHoldActive = false;
    private boolean hasToggledDriveModeThisHold = false;

    private final Timer rumbleTimer = new Timer();
    private boolean rumbleActive = false;

    public RobotContainer() {
        driveMaxTurnSpeedPct = Preferences.getDouble(PREF_DRIVE_MAX_TURN, DEFAULT_DRIVE_MAX_TURN);
        driveCapIntakeOutPct = Preferences.getDouble(PREF_DRIVE_CAP_INTAKE, DEFAULT_DRIVE_CAP_INTAKE);
        SmartDashboard.putNumber(KEY_DRIVE_MAX_TURN_SPEED, driveMaxTurnSpeedPct);
        SmartDashboard.putNumber(KEY_DRIVE_CAP_INTAKE_OUT, driveCapIntakeOutPct);

        autoChooser.setDefaultOption(AUTO_DO_NOTHING, AUTO_DO_NOTHING);
        autoChooser.addOption(AUTO_DRIVE_8FT, AUTO_DRIVE_8FT);
        SmartDashboard.putData("Auto - Mode", autoChooser);

        configureBindings();
    }

    private void configureBindings() {
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() -> {
                double rawForward = -driver.getLeftY();
                double rawStrafe  = -driver.getLeftX();
                double rawTurn    = -driver.getRightX();

                double forward = MathUtil.applyDeadband(rawForward, Constants.Controllers.DEADBAND);
                double strafe  = MathUtil.applyDeadband(rawStrafe, Constants.Controllers.DEADBAND);
                double turn    = MathUtil.applyDeadband(rawTurn, Constants.Controllers.DEADBAND);

                // UNK cubic throttle curves: smooth low-speed control, full top end
                forward = (0.2 * forward) + (0.8 * forward * forward * forward);
                strafe  = (0.2 * strafe)  + (0.8 * strafe  * strafe  * strafe);
                turn    = (0.4 * turn)    + (0.6 * turn    * turn    * turn);

                double speedScale = driveSpeedPercent / 100.0;
                double turnScale  = MathUtil.clamp(driveMaxTurnSpeedPct, 0.0, 100.0) / 100.0;
                double intakeCap  = intakeRack.isExtended()
                    ? MathUtil.clamp(driveCapIntakeOutPct, 0.0, 100.0) / 100.0
                    : 1.0;

                double vx = forward * MaxSpeed * speedScale * intakeCap;
                double vy = strafe  * MaxSpeed * speedScale * intakeCap;
                double omega = turn * MaxAngularRate * speedScale * turnScale;

                SmartDashboard.putNumber("Swerve/RightStickX", driver.getRightX());
                SmartDashboard.putNumber("Swerve/CommandedOmegaDegPerSec", Math.toDegrees(omega));

                if (isFieldCentric) {
                    return fieldCentricDrive
                        .withVelocityX(vx)
                        .withVelocityY(vy)
                        .withRotationalRate(omega);
                } else {
                    return robotCentricDrive
                        .withVelocityX(vx)
                        .withVelocityY(vy)
                        .withRotationalRate(omega);
                }
            })
        );

        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        // Outside Test mode: Y = X-brake (A and X are used for Field/Robot toggle and speed cycle)
        final var notTest = RobotModeTriggers.test().negate();
        driver.y().and(notTest).whileTrue(drivetrain.applyRequest(() -> brake));

        // Swerve checks for Test mode (robot on blocks)
        SwerveTestMode.configure(driver, drivetrain);

        // Start: zero field-centric forward
        driver.start().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(logger::telemeterize);

        // Mechanism controls (driver)
        driver.leftBumper()
            .onTrue(intakeRack.extendCommand())
            .onFalse(intakeRack.retractCommand());

        driver.rightTrigger().whileTrue(intakeRoller.runCommand(RollerState.IN));
        driver.rightBumper().whileTrue(intakeRoller.runCommand(RollerState.OUT));
    }

    /** Called periodically from Robot_BTK.robotPeriodic() to update drive toggles, rumble, and dashboard. */
    public void periodic() {
        // Sync editable drive tuning from SmartDashboard
        double dashTurn = MathUtil.clamp(
            SmartDashboard.getNumber(KEY_DRIVE_MAX_TURN_SPEED, driveMaxTurnSpeedPct), 0.0, 100.0);
        if (dashTurn != driveMaxTurnSpeedPct) {
            driveMaxTurnSpeedPct = dashTurn;
            Preferences.setDouble(PREF_DRIVE_MAX_TURN, driveMaxTurnSpeedPct);
        }

        double dashCap = MathUtil.clamp(
            SmartDashboard.getNumber(KEY_DRIVE_CAP_INTAKE_OUT, driveCapIntakeOutPct), 0.0, 100.0);
        if (dashCap != driveCapIntakeOutPct) {
            driveCapIntakeOutPct = dashCap;
            Preferences.setDouble(PREF_DRIVE_CAP_INTAKE, driveCapIntakeOutPct);
        }

        // Handle 0.3s haptic rumble pulse
        if (rumbleActive && rumbleTimer.get() >= 0.3) {
            driver.getHID().setRumble(RumbleType.kBothRumble, 0.0);
            rumbleActive = false;
            rumbleTimer.stop();
        }

        // Only process Teleop drive mode / speed buttons outside Test mode
        if (!DriverStation.isTest()) {
            // Button 1 (hold 1.0s): toggle Field-Centric <-> Robot-Centric
            boolean modeHeld = driver.getHID().getRawButton(BTN_DRIVE_MODE_HOLD);
            if (modeHeld) {
                if (!driveModeHoldActive) {
                    driveModeHoldActive = true;
                    hasToggledDriveModeThisHold = false;
                    driveModeHoldTimer.restart();
                } else if (!hasToggledDriveModeThisHold && driveModeHoldTimer.get() >= DRIVE_MODE_HOLD_SEC) {
                    isFieldCentric = !isFieldCentric;
                    triggerRumble();
                    hasToggledDriveModeThisHold = true;
                }
            } else {
                driveModeHoldActive = false;
                hasToggledDriveModeThisHold = false;
                driveModeHoldTimer.stop();
                driveModeHoldTimer.reset();
            }

            // Button 3 (press): cycle speed 100 -> 75 -> 50 -> 35%
            if (driver.getHID().getRawButtonPressed(BTN_SPEED_CYCLE)) {
                driveSpeedPercent = switch (driveSpeedPercent) {
                    case 100 -> 75;
                    case 75  -> 50;
                    case 50  -> 35;
                    default  -> 100;
                };
            }
        }

        SmartDashboard.putString("Drive - Mode", isFieldCentric ? "Field-Centric" : "Robot-Centric");
        SmartDashboard.putNumber("Drive - Mode Hold Sec", driveModeHoldActive ? driveModeHoldTimer.get() : 0.0);
        SmartDashboard.putNumber("Drive - Speed %", driveSpeedPercent);
    }

    public void restoreDriveDefaults() {
        driveMaxTurnSpeedPct = DEFAULT_DRIVE_MAX_TURN;
        driveCapIntakeOutPct = DEFAULT_DRIVE_CAP_INTAKE;
        Preferences.setDouble(PREF_DRIVE_MAX_TURN, driveMaxTurnSpeedPct);
        Preferences.setDouble(PREF_DRIVE_CAP_INTAKE, driveCapIntakeOutPct);
        SmartDashboard.putNumber(KEY_DRIVE_MAX_TURN_SPEED, driveMaxTurnSpeedPct);
        SmartDashboard.putNumber(KEY_DRIVE_CAP_INTAKE_OUT, driveCapIntakeOutPct);
    }

    private void triggerRumble() {
        rumbleActive = true;
        rumbleTimer.restart();
        driver.getHID().setRumble(RumbleType.kBothRumble, 0.85);
    }

    public Command getAutonomousCommand() {
        final var idle = new SwerveRequest.Idle();

        if (AUTO_DO_NOTHING.equals(autoChooser.getSelected())) {
            return drivetrain.applyRequest(() -> idle);
        }

        final var autoDrive = new SwerveRequest.FieldCentricFacingAngle()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
        autoDrive.HeadingController.setPID(5.0, 0.0, 0.0);
        autoDrive.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

        final double targetMeters = Units.feetToMeters(8.0); // 2.4384 m
        final Translation2d[] start = new Translation2d[1];
        final Rotation2d[] startHeading = new Rotation2d[1];

        return Commands.sequence(
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            drivetrain.runOnce(() -> {
                var pose = drivetrain.getState().Pose;
                start[0] = pose.getTranslation();
                startHeading[0] = pose.getRotation();
            }),
            drivetrain.applyRequest(() ->
                autoDrive.withVelocityX(0.75)
                    .withVelocityY(0)
                    .withTargetDirection(startHeading[0])
            )
            .until(() -> drivetrain.getState().Pose.getTranslation().getDistance(start[0]) >= targetMeters)
            .withTimeout(10.0),
            drivetrain.applyRequest(() -> idle)
        );
    }
}
