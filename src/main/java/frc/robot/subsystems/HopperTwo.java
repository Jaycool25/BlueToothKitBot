package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.generated.TunerConstants;
    
public class HopperTwo extends SubsystemBase {
    // motor rotations from retracted position. 
    private static final double EXTENDED_POSITION = frc.robot.Constants.Hopper.EXTENDED_POSITION2;
    private static final double RETRACTED_POSITION = frc.robot.Constants.Hopper.RETRACTED_POSITION2;
    private final TalonFX hopperMotor;
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0);
    private final DutyCycleOut manualRequest = new DutyCycleOut(0);

    public HopperTwo() {
        hopperMotor = new TalonFX(Constants.Hopper.HOPPER2_MOTOR_ID, TunerConstants.kCANBus);

        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        // temporary values to change, 
        config.Slot0.kP = 2.0;   
        config.Slot0.kD = 0.0;

        config.MotionMagic.MotionMagicCruiseVelocity = 20; // rot/s
        config.MotionMagic.MotionMagicAcceleration = 40;   // rot/s^2

        config.CurrentLimits.StatorCurrentLimit = 30;
        config.CurrentLimits.StatorCurrentLimitEnable = true;

        hopperMotor.getConfigurator().apply(config);

        // assume the hopper is fully retracted when the robot powers on
        hopperMotor.setPosition(RETRACTED_POSITION);
    }

    public void extend() { goTo(EXTENDED_POSITION); }
    public void retract() { goTo(RETRACTED_POSITION); }

    public void goTo(double rotations) {
        hopperMotor.setControl(positionRequest.withPosition(rotations));
    }

    /** not necessarily needed */
    //public void setPower(double power) {
    //    hopperMotor.setControl(manualRequest.withOutput(power));
    //}

    public double getPosition() {
        return hopperMotor.getPosition().getValueAsDouble();
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Hopper/Position", getPosition());
    }
}