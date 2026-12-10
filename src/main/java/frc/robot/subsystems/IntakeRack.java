package frc.robot.subsystems;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.generated.TunerConstants;

/**
 * Dual-Kraken X60 rack-over-bumper intake extension subsystem ("Intake In-Out").
 * Probes both motors on startup; if either is disconnected, commands safely no-op
 * so the drivetrain remains usable without CAN errors or twisting the rack.
 */
public class IntakeRack extends SubsystemBase {
    private static final String KEY_TARGET_ROTATIONS = "Intake In-Out - Target Rotations (def 5.0)";
    private static final String KEY_CURRENT_LIMIT    = "Intake In-Out - Current Limit Amps (def 40.0)";
    private static final String KEY_TIMEOUT_SEC      = "Intake In-Out - Timeout Sec (def 2.5)";

    private static final String PREF_TARGET_ROTATIONS = "IntakeInOut/TargetRotations";
    private static final String PREF_CURRENT_LIMIT    = "IntakeInOut/CurrentLimitAmps";
    private static final String PREF_TIMEOUT_SEC      = "IntakeInOut/TimeoutSec";

    private final TalonFX leaderMotor;
    private final TalonFX followerMotor;

    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0);
    private final NeutralOut neutralRequest = new NeutralOut();

    private final boolean leaderConnected;
    private final boolean followerConnected;
    private final boolean connected;

    private double extendedTargetRot;
    private double statorCurrentLimitAmps;
    private double timeoutSec;

    private double targetPositionRot = Constants.IntakeRack.RETRACTED_POSITION_ROT;
    private boolean isMoving = false;
    private boolean fault = false;
    private final Timer moveTimer = new Timer();

    public IntakeRack() {
        leaderMotor = new TalonFX(Constants.IntakeRack.LEADER_MOTOR_ID, TunerConstants.kCANBus);
        followerMotor = new TalonFX(Constants.IntakeRack.FOLLOWER_MOTOR_ID, TunerConstants.kCANBus);

        extendedTargetRot = Preferences.getDouble(PREF_TARGET_ROTATIONS, Constants.IntakeRack.EXTENDED_POSITION_ROT);
        statorCurrentLimitAmps = Preferences.getDouble(PREF_CURRENT_LIMIT, Constants.IntakeRack.STATOR_CURRENT_LIMIT_AMPS);
        timeoutSec = Preferences.getDouble(PREF_TIMEOUT_SEC, Constants.IntakeRack.TIMEOUT_SEC);

        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        config.Slot0.kP = Constants.IntakeRack.KP;
        config.Slot0.kD = Constants.IntakeRack.KD;

        config.MotionMagic.MotionMagicCruiseVelocity = Constants.IntakeRack.MOTION_MAGIC_CRUISE_VELOCITY;
        config.MotionMagic.MotionMagicAcceleration = Constants.IntakeRack.MOTION_MAGIC_ACCELERATION;

        config.CurrentLimits.StatorCurrentLimit = statorCurrentLimitAmps;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = Constants.IntakeRack.SUPPLY_CURRENT_LIMIT_AMPS;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        double timeout = Constants.IntakeRack.CAN_CONFIG_TIMEOUT_SEC;
        StatusCode leaderStatus = leaderMotor.getConfigurator().apply(config, timeout);
        StatusCode followerStatus = followerMotor.getConfigurator().apply(config, timeout);

        leaderConnected = leaderStatus.isOK();
        followerConnected = followerStatus.isOK();
        connected = leaderConnected && followerConnected;

        if (connected) {
            // Assume the rack starts fully retracted at power-on
            leaderMotor.setPosition(Constants.IntakeRack.RETRACTED_POSITION_ROT, timeout);
            MotorAlignmentValue alignment = Constants.IntakeRack.OPPOSE_FOLLOWER
                ? MotorAlignmentValue.Opposed
                : MotorAlignmentValue.Aligned;
            followerMotor.setControl(new Follower(Constants.IntakeRack.LEADER_MOTOR_ID, alignment));
        } else {
            DriverStation.reportWarning(
                String.format(
                    "Intake In-Out disabled (leader ID %d connected=%b, follower ID %d connected=%b). Robot will still drive.",
                    Constants.IntakeRack.LEADER_MOTOR_ID, leaderConnected,
                    Constants.IntakeRack.FOLLOWER_MOTOR_ID, followerConnected
                ),
                false
            );
        }

        publishTunables();
    }

    public boolean isConnected() {
        return connected;
    }

    public void extend() {
        goTo(extendedTargetRot);
    }

    public void retract() {
        goTo(Constants.IntakeRack.RETRACTED_POSITION_ROT);
    }

    public void goTo(double rotations) {
        targetPositionRot = rotations;
        fault = false;
        if (!connected) {
            return;
        }
        isMoving = true;
        moveTimer.restart();
        leaderMotor.setControl(positionRequest.withPosition(rotations));
    }

    public void stop() {
        isMoving = false;
        moveTimer.stop();
        if (!connected) {
            return;
        }
        leaderMotor.setControl(neutralRequest);
    }

    public double getPositionRot() {
        if (!leaderConnected) {
            return 0.0;
        }
        return leaderMotor.getPosition().getValueAsDouble();
    }

    public boolean atTarget() {
        return Math.abs(getPositionRot() - targetPositionRot) <= Constants.IntakeRack.POSITION_TOLERANCE_ROT;
    }

    public boolean isExtended() {
        return connected && Math.abs(targetPositionRot - Constants.IntakeRack.RETRACTED_POSITION_ROT) > 0.01;
    }

    public void restoreDefaults() {
        extendedTargetRot = Constants.IntakeRack.EXTENDED_POSITION_ROT;
        statorCurrentLimitAmps = Constants.IntakeRack.STATOR_CURRENT_LIMIT_AMPS;
        timeoutSec = Constants.IntakeRack.TIMEOUT_SEC;

        Preferences.setDouble(PREF_TARGET_ROTATIONS, extendedTargetRot);
        Preferences.setDouble(PREF_CURRENT_LIMIT, statorCurrentLimitAmps);
        Preferences.setDouble(PREF_TIMEOUT_SEC, timeoutSec);

        applyCurrentLimit(statorCurrentLimitAmps);
        publishTunables();
    }

    public Command extendCommand() {
        return runOnce(this::extend);
    }

    public Command retractCommand() {
        return runOnce(this::retract);
    }

    public Command stopCommand() {
        return runOnce(this::stop);
    }

    @Override
    public void periodic() {
        syncTunablesFromDashboard();

        if (connected && isMoving) {
            if (atTarget()) {
                isMoving = false;
                moveTimer.stop();
            } else if (moveTimer.get() > timeoutSec) {
                fault = true;
                isMoving = false;
                moveTimer.stop();
                leaderMotor.setControl(neutralRequest);
            }
        }

        String state;
        if (!connected) {
            state = "DISCONNECTED";
        } else if (fault) {
            state = "FAULT";
        } else if (!atTarget()) {
            state = "MOVING";
        } else if (Math.abs(targetPositionRot - Constants.IntakeRack.RETRACTED_POSITION_ROT) < 0.01) {
            state = "RETRACTED";
        } else {
            state = "EXTENDED";
        }

        SmartDashboard.putBoolean("Intake In-Out - Connected", connected);
        SmartDashboard.putBoolean("Intake In-Out - Leader Connected", leaderConnected);
        SmartDashboard.putBoolean("Intake In-Out - Follower Connected", followerConnected);
        SmartDashboard.putString("Intake In-Out - State", state);
        SmartDashboard.putNumber("Intake In-Out - Position Rot", getPositionRot());
        SmartDashboard.putBoolean("Intake In-Out - At Target", connected && atTarget());
        SmartDashboard.putBoolean("Intake In-Out - Fault", fault);
        SmartDashboard.putNumber(
            "Intake In-Out - Amps",
            leaderConnected ? leaderMotor.getStatorCurrent().getValueAsDouble() : 0.0
        );
    }

    private void publishTunables() {
        SmartDashboard.putNumber(KEY_TARGET_ROTATIONS, extendedTargetRot);
        SmartDashboard.putNumber(KEY_CURRENT_LIMIT, statorCurrentLimitAmps);
        SmartDashboard.putNumber(KEY_TIMEOUT_SEC, timeoutSec);
    }

    private void syncTunablesFromDashboard() {
        double dashTarget = SmartDashboard.getNumber(KEY_TARGET_ROTATIONS, extendedTargetRot);
        if (dashTarget != extendedTargetRot) {
            extendedTargetRot = dashTarget;
            Preferences.setDouble(PREF_TARGET_ROTATIONS, extendedTargetRot);
        }

        double dashLimit = MathUtil.clamp(
            SmartDashboard.getNumber(KEY_CURRENT_LIMIT, statorCurrentLimitAmps),
            5.0,
            120.0
        );
        if (dashLimit != statorCurrentLimitAmps) {
            statorCurrentLimitAmps = dashLimit;
            Preferences.setDouble(PREF_CURRENT_LIMIT, statorCurrentLimitAmps);
            applyCurrentLimit(statorCurrentLimitAmps);
        }

        double dashTimeout = Math.max(0.2, SmartDashboard.getNumber(KEY_TIMEOUT_SEC, timeoutSec));
        if (dashTimeout != timeoutSec) {
            timeoutSec = dashTimeout;
            Preferences.setDouble(PREF_TIMEOUT_SEC, timeoutSec);
        }
    }

    private void applyCurrentLimit(double amps) {
        if (!connected) {
            return;
        }
        double timeout = Constants.IntakeRack.CAN_CONFIG_TIMEOUT_SEC;
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        leaderMotor.getConfigurator().refresh(limits, timeout);
        limits.StatorCurrentLimit = amps;
        leaderMotor.getConfigurator().apply(limits, timeout);
        followerMotor.getConfigurator().apply(limits, timeout);
    }
}
