package frc.robot.subsystems;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.generated.TunerConstants;

/**
 * Single-Kraken X44 intake roller subsystem ("Intake Roller").
 * Probes the motor on startup; if disconnected, commands safely no-op
 * so the drivetrain remains usable without CAN errors.
 */
public class IntakeRoller extends SubsystemBase {
    public enum RollerState {
        IN,
        OUT,
        OFF
    }

    private static final String KEY_IN_SPEED_PCT   = "Intake Roller - In Speed % (0-100, def 50)";
    private static final String KEY_OUT_SPEED_PCT  = "Intake Roller - Out Speed % (0-100, def 50)";
    private static final String KEY_CURRENT_LIMIT  = "Intake Roller - Current Limit Amps (def 35.0)";

    private static final String PREF_IN_SPEED_PCT  = "IntakeRoller/InSpeedPct";
    private static final String PREF_OUT_SPEED_PCT = "IntakeRoller/OutSpeedPct";
    private static final String PREF_CURRENT_LIMIT = "IntakeRoller/CurrentLimitAmps";

    private final TalonFX rollerMotor;
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0);
    private final boolean connected;

    private double inSpeedPct;
    private double outSpeedPct;
    private double statorCurrentLimitAmps;
    private RollerState currentState = RollerState.OFF;

    public IntakeRoller() {
        rollerMotor = new TalonFX(Constants.IntakeRoller.MOTOR_ID, TunerConstants.kCANBus);

        inSpeedPct = Preferences.getDouble(PREF_IN_SPEED_PCT, Constants.IntakeRoller.IN_SPEED_PCT);
        outSpeedPct = Preferences.getDouble(PREF_OUT_SPEED_PCT, Constants.IntakeRoller.OUT_SPEED_PCT);
        statorCurrentLimitAmps = Preferences.getDouble(PREF_CURRENT_LIMIT, Constants.IntakeRoller.STATOR_CURRENT_LIMIT_AMPS);

        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        config.CurrentLimits.StatorCurrentLimit = statorCurrentLimitAmps;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = Constants.IntakeRoller.SUPPLY_CURRENT_LIMIT_AMPS;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        StatusCode status = rollerMotor.getConfigurator().apply(
            config,
            Constants.IntakeRoller.CAN_CONFIG_TIMEOUT_SEC
        );
        connected = status.isOK();

        if (!connected) {
            DriverStation.reportWarning(
                String.format(
                    "Intake Roller disabled (motor ID %d not detected). Robot will still drive.",
                    Constants.IntakeRoller.MOTOR_ID
                ),
                false
            );
        }

        publishTunables();
    }

    public boolean isConnected() {
        return connected;
    }

    public void setState(RollerState state) {
        currentState = state;
        switch (state) {
            case IN -> setDutyCycle(inSpeedPct / 100.0);
            case OUT -> setDutyCycle(-(outSpeedPct / 100.0));
            case OFF -> setDutyCycle(0.0);
        }
    }

    public void setDutyCycle(double dutyCycle) {
        if (!connected) {
            return;
        }
        rollerMotor.setControl(dutyCycleRequest.withOutput(dutyCycle));
    }

    public void stop() {
        setState(RollerState.OFF);
    }

    public void restoreDefaults() {
        inSpeedPct = Constants.IntakeRoller.IN_SPEED_PCT;
        outSpeedPct = Constants.IntakeRoller.OUT_SPEED_PCT;
        statorCurrentLimitAmps = Constants.IntakeRoller.STATOR_CURRENT_LIMIT_AMPS;

        Preferences.setDouble(PREF_IN_SPEED_PCT, inSpeedPct);
        Preferences.setDouble(PREF_OUT_SPEED_PCT, outSpeedPct);
        Preferences.setDouble(PREF_CURRENT_LIMIT, statorCurrentLimitAmps);

        applyCurrentLimit(statorCurrentLimitAmps);
        publishTunables();
    }

    public Command runCommand(RollerState state) {
        return startEnd(() -> setState(state), this::stop);
    }

    @Override
    public void periodic() {
        syncTunablesFromDashboard();

        SmartDashboard.putBoolean("Intake Roller - Connected", connected);
        SmartDashboard.putString("Intake Roller - State", connected ? currentState.name() : "DISCONNECTED");
        SmartDashboard.putNumber(
            "Intake Roller - Amps",
            connected ? rollerMotor.getStatorCurrent().getValueAsDouble() : 0.0
        );
    }

    private void publishTunables() {
        SmartDashboard.putNumber(KEY_IN_SPEED_PCT, inSpeedPct);
        SmartDashboard.putNumber(KEY_OUT_SPEED_PCT, outSpeedPct);
        SmartDashboard.putNumber(KEY_CURRENT_LIMIT, statorCurrentLimitAmps);
    }

    private void syncTunablesFromDashboard() {
        double dashIn = MathUtil.clamp(SmartDashboard.getNumber(KEY_IN_SPEED_PCT, inSpeedPct), 0.0, 100.0);
        if (dashIn != inSpeedPct) {
            inSpeedPct = dashIn;
            Preferences.setDouble(PREF_IN_SPEED_PCT, inSpeedPct);
        }

        double dashOut = MathUtil.clamp(SmartDashboard.getNumber(KEY_OUT_SPEED_PCT, outSpeedPct), 0.0, 100.0);
        if (dashOut != outSpeedPct) {
            outSpeedPct = dashOut;
            Preferences.setDouble(PREF_OUT_SPEED_PCT, outSpeedPct);
        }

        double dashLimit = MathUtil.clamp(
            SmartDashboard.getNumber(KEY_CURRENT_LIMIT, statorCurrentLimitAmps),
            5.0,
            80.0
        );
        if (dashLimit != statorCurrentLimitAmps) {
            statorCurrentLimitAmps = dashLimit;
            Preferences.setDouble(PREF_CURRENT_LIMIT, statorCurrentLimitAmps);
            applyCurrentLimit(statorCurrentLimitAmps);
        }
    }

    private void applyCurrentLimit(double amps) {
        if (!connected) {
            return;
        }
        double timeout = Constants.IntakeRoller.CAN_CONFIG_TIMEOUT_SEC;
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        rollerMotor.getConfigurator().refresh(limits, timeout);
        limits.StatorCurrentLimit = amps;
        rollerMotor.getConfigurator().apply(limits, timeout);
    }
}
