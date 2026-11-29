package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Hopper extends SubsystemBase{
    private final TalonFX hopperMotor;

    private HopperStates state = HopperStates.OFF;
    //private final TalonFX altIntakeMotor;
    private final CANBus canbus = TunerConstants.kCANBus;
    public Hopper() {
        //create config object 
        TalonFXConfiguration hopperConfig = new TalonFXConfiguration();

        hopperMotor = new TalonFX(Constants.Hopper.HOPPER_MOTOR_CURRENT_LIMIT, canbus);

        hopperConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        hopperConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        hopperMotor.getConfigurator().apply(hopperConfig);

        
    }

    private static final double RETRACTED_POSITION = 0.0;
    private static final double EXTENDED_POSITION = 10.0;
    private static final double POSITION_TOLERANCE = 2.0; // widened from 0.5 to absorb normal settling error

    private static final double COAST_HOMING_DURATION_SEC = 1.0; // widened from 1.5 — give the spring more time to fully return

    private static final double SPRING_FEEDFORWARD_VOLTS_PER_ROTATION = 2.0; // TODO — extra holding volts scaled by current extension, approximates the return spring's increasing force

    private static final double STALL_CURRENT_THRESHOLD_AMPS = 30.0;
    private static final double STALL_VELOCITY_THRESHOLD_RPS = 0.5;
    private static final double STALL_DEBOUNCE_SEC = 0.25;

    private static final double MOTION_MAGIC_CRUISE_VELOCITY = 30.0; // rot/s
    private static final double MOTION_MAGIC_ACCELERATION = 60.0; // rot/s^2

    public enum HopperStates {
        // Inward, off, outward
        RETRACTED,
        EXTENDED,
        OFF,
        POSITIONING;
    }

    public void setHopper(HopperStates state) {
        switch (state) {
            case RETRACTED:
                setRawPower(0.01);
                break;
            case EXTENDED:
                setRawPower(-0.01);
                break;
            case OFF:
                setRawPower(0);
                break;
        }
    }

    public void extend() {
        setHopper(HopperStates.EXTENDED);
    }
    public void retract() {
        setHopper(HopperStates.RETRACTED);
    }
    public void setTargetPosition(double targetPosition) {
        targetPosition = Math.max(RETRACTED_POSITION, Math.min(EXTENDED_POSITION, targetPosition));
        state = HopperStates.POSITIONING;
    }

    @Ovverride
    public void periodic() {
        switch (state) {
            case POSITIONING:
                double currentPosition = hopperMotor.getPosition().getValue();
                double targetPosition = Math.max(RETRACTED_POSITION, Math.min(EXTENDED_POSITION, targetPosition));
                if (Math.abs(currentPosition - targetPosition) <= POSITION_TOLERANCE) {
                    state = HopperStates.OFF;
                    setRawPower(0);
                } else {
                    double feedforwardVolts = SPRING_FEEDFORWARD_VOLTS_PER_ROTATION * (targetPosition - currentPosition);
                    double motionMagicVolts = calculateMotionMagicVolts(currentPosition, targetPosition);
                    setRawPower(feedforwardVolts + motionMagicVolts);
                }
                break;
            case OFF:
                setRawPower(0);
                break;
        }
    }

}
