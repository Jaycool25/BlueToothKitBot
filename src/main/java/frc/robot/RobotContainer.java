package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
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

    // Standard Xbox controller mappings
    private static final double DRIVE_MODE_HOLD_SEC = 1.0; // Hold A for 1.0s to swap Field <-> Robot-Centric

    private static final String KEY_DRIVE_ZERO_FORWARD   = "Drive - Zero Forward";
    private static final String KEY_DRIVE_MAX_TURN_SPEED = "Drive - Max Turn Speed % (0-100, def 80)";
    private static final String KEY_DRIVE_CAP_INTAKE_OUT = "Drive - Cap (Intake Out) % (0-100, def 65)";
    private static final String PREF_DRIVE_MAX_TURN      = "Drive/MaxTurnSpeedPct";
    private static final String PREF_DRIVE_CAP_INTAKE    = "Drive/CapIntakeOutPct";
    private static final double DEFAULT_DRIVE_MAX_TURN   = 80.0;
    private static final double DEFAULT_DRIVE_CAP_INTAKE = 65.0;

    private static final String AUTO_DO_NOTHING = "Do Nothing";
    private static final String AUTO_DRIVE_8FT  = "Drive Forward";

    private static final String KEY_AUTO_TARGET_DIST_FT = "Auto - Target Distance (ft) (def 8.0)";
    private static final String KEY_AUTO_SPEED_MPS      = "Auto - Speed (m/s) (def 0.75)";
    private static final String KEY_AUTO_TIMEOUT_SEC    = "Auto - Timeout Sec (def 10.0)";
    private static final String KEY_AUTO_ZERO_DIST      = "Auto - Zero Distance";
    private static final String PREF_AUTO_TARGET_DIST   = "Auto/TargetDistanceFt";
    private static final String PREF_AUTO_SPEED         = "Auto/SpeedMps";
    private static final String PREF_AUTO_TIMEOUT       = "Auto/TimeoutSec";
    private static final double DEFAULT_AUTO_DIST_FT    = 8.0;
    private static final double DEFAULT_AUTO_SPEED_MPS  = 0.75;
    private static final double DEFAULT_AUTO_TIMEOUT    = 10.0;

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

    private double autoTargetDistFt;
    private double autoSpeedMps;
    private double autoTimeoutSec;
    private Translation2d autoMeasureOrigin = new Translation2d();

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
        SmartDashboard.putBoolean(KEY_DRIVE_ZERO_FORWARD, false);

        autoTargetDistFt = Preferences.getDouble(PREF_AUTO_TARGET_DIST, DEFAULT_AUTO_DIST_FT);
        autoSpeedMps     = Preferences.getDouble(PREF_AUTO_SPEED, DEFAULT_AUTO_SPEED_MPS);
        autoTimeoutSec   = Preferences.getDouble(PREF_AUTO_TIMEOUT, DEFAULT_AUTO_TIMEOUT);
        SmartDashboard.putNumber(KEY_AUTO_TARGET_DIST_FT, autoTargetDistFt);
        SmartDashboard.putNumber(KEY_AUTO_SPEED_MPS, autoSpeedMps);
        SmartDashboard.putNumber(KEY_AUTO_TIMEOUT_SEC, autoTimeoutSec);
        SmartDashboard.putBoolean(KEY_AUTO_ZERO_DIST, false);
        autoMeasureOrigin = drivetrain.getState().Pose.getTranslation();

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

        // Menu (Start) button: zero field-centric forward (works even while Disabled)
        driver.start().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric).ignoringDisable(true));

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

        // Sync editable auto tuning from SmartDashboard
        double dashAutoDist = Math.max(0.0, SmartDashboard.getNumber(KEY_AUTO_TARGET_DIST_FT, autoTargetDistFt));
        if (dashAutoDist != autoTargetDistFt) {
            autoTargetDistFt = dashAutoDist;
            Preferences.setDouble(PREF_AUTO_TARGET_DIST, autoTargetDistFt);
        }

        double dashAutoSpeed = MathUtil.clamp(SmartDashboard.getNumber(KEY_AUTO_SPEED_MPS, autoSpeedMps), 0.1, 3.0);
        if (dashAutoSpeed != autoSpeedMps) {
            autoSpeedMps = dashAutoSpeed;
            Preferences.setDouble(PREF_AUTO_SPEED, autoSpeedMps);
        }

        double dashAutoTimeout = Math.max(0.5, SmartDashboard.getNumber(KEY_AUTO_TIMEOUT_SEC, autoTimeoutSec));
        if (dashAutoTimeout != autoTimeoutSec) {
            autoTimeoutSec = dashAutoTimeout;
            Preferences.setDouble(PREF_AUTO_TIMEOUT, autoTimeoutSec);
        }

        if (SmartDashboard.getBoolean(KEY_DRIVE_ZERO_FORWARD, false)) {
            drivetrain.seedFieldCentric();
            SmartDashboard.putBoolean(KEY_DRIVE_ZERO_FORWARD, false);
        }

        if (SmartDashboard.getBoolean(KEY_AUTO_ZERO_DIST, false)) {
            autoMeasureOrigin = drivetrain.getState().Pose.getTranslation();
            SmartDashboard.putBoolean(KEY_AUTO_ZERO_DIST, false);
        }

        // Handle 0.3s haptic rumble pulse
        if (rumbleActive && rumbleTimer.get() >= 0.3) {
            driver.getHID().setRumble(RumbleType.kBothRumble, 0.0);
            rumbleActive = false;
            rumbleTimer.stop();
        }

        // Only process Teleop drive mode / speed buttons outside Test mode
        if (!DriverStation.isTest()) {
            // A button (hold 1.0s): toggle Field-Centric <-> Robot-Centric
            boolean modeHeld = driver.getHID().getAButton();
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

            // X button (press): cycle speed 100 -> 75 -> 50 -> 35%
            if (driver.getHID().getXButtonPressed()) {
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
        double angleFromForwardDeg = Math.round(
            drivetrain.getState().Pose.getRotation()
                .minus(drivetrain.getOperatorForwardDirection())
                .getDegrees()
        );
        SmartDashboard.putNumber("Drive - Angle from Forward (deg)", angleFromForwardDeg);
        double measuredFeet = Units.metersToFeet(
            drivetrain.getState().Pose.getTranslation().getDistance(autoMeasureOrigin)
        );
        SmartDashboard.putNumber("Auto - Measured Distance (ft)", measuredFeet);
    }

    public void restoreDriveDefaults() {
        driveMaxTurnSpeedPct = DEFAULT_DRIVE_MAX_TURN;
        driveCapIntakeOutPct = DEFAULT_DRIVE_CAP_INTAKE;
        Preferences.setDouble(PREF_DRIVE_MAX_TURN, driveMaxTurnSpeedPct);
        Preferences.setDouble(PREF_DRIVE_CAP_INTAKE, driveCapIntakeOutPct);
        SmartDashboard.putNumber(KEY_DRIVE_MAX_TURN_SPEED, driveMaxTurnSpeedPct);
        SmartDashboard.putNumber(KEY_DRIVE_CAP_INTAKE_OUT, driveCapIntakeOutPct);
        SmartDashboard.putBoolean(KEY_DRIVE_ZERO_FORWARD, false);
    }

    public void restoreAutoDefaults() {
        autoTargetDistFt = DEFAULT_AUTO_DIST_FT;
        autoSpeedMps = DEFAULT_AUTO_SPEED_MPS;
        autoTimeoutSec = DEFAULT_AUTO_TIMEOUT;
        Preferences.setDouble(PREF_AUTO_TARGET_DIST, autoTargetDistFt);
        Preferences.setDouble(PREF_AUTO_SPEED, autoSpeedMps);
        Preferences.setDouble(PREF_AUTO_TIMEOUT, autoTimeoutSec);
        SmartDashboard.putNumber(KEY_AUTO_TARGET_DIST_FT, autoTargetDistFt);
        SmartDashboard.putNumber(KEY_AUTO_SPEED_MPS, autoSpeedMps);
        SmartDashboard.putNumber(KEY_AUTO_TIMEOUT_SEC, autoTimeoutSec);
    }

    private void triggerRumble() {
        rumbleActive = true;
        rumbleTimer.restart();
        driver.getHID().setRumble(RumbleType.kBothRumble, 0.85);
    }

    public Command getAutonomousCommand() {
        final var idle = new SwerveRequest.Idle();

        String selected = autoChooser.getSelected();
        if (selected == null || AUTO_DO_NOTHING.equals(selected)) {
            return drivetrain.applyRequest(() -> idle);
        }

        final var headingPid = new PIDController(5.0, 0.0, 0.0);
        headingPid.enableContinuousInput(-Math.PI, Math.PI);

        final double targetMeters = Units.feetToMeters(autoTargetDistFt);
        final double speedMps = autoSpeedMps;
        final double timeoutSec = autoTimeoutSec;
        final Translation2d[] start = new Translation2d[1];
        final Rotation2d[] startHeading = new Rotation2d[1];

        return Commands.sequence(
            drivetrain.runOnce(() -> {
                var pose = drivetrain.getState().Pose;
                start[0] = pose.getTranslation();
                autoMeasureOrigin = start[0];
                startHeading[0] = pose.getRotation();
            }),
            drivetrain.applyRequest(() ->
                robotCentricDrive.withVelocityX(speedMps)
                    .withVelocityY(0)
                    .withRotationalRate(
                        headingPid.calculate(
                            drivetrain.getState().Pose.getRotation().getRadians(),
                            startHeading[0].getRadians()
                        )
                    )
            )
            .until(() -> drivetrain.getState().Pose.getTranslation().getDistance(start[0]) >= targetMeters)
            .withTimeout(timeoutSec),
            drivetrain.applyRequest(() -> idle)
        );
    }
}
