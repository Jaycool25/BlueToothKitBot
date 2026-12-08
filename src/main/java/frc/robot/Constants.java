package frc.robot;

public class Constants {
    public static class Controllers {
        //Driver and Operator Contoller
        public static final int DRIVER_PORT = 0;

        //Controller
        public static final double DEADBAND = 0.08;
    }

    public interface Intake {
        static final int INTAKE_MOTOR_ID = 13; // TODO confirm in Phoenix Tuner X (0-12 are used by swerve)
        public static final int INTAKE_MOTOR_CURRENT_LIMIT = 40;
    }
    public interface Belt {
        static final int BELT_MOTOR_ID = 14; // TODO confirm in Phoenix Tuner X (0-12 are used by swerve)
        public static final int BELT_MOTOR_CURRENT_LIMIT = 40;
    }
    public interface Hopper {
        static final int HOPPER_MOTOR_ID = 15; // TODO confirm in Phoenix Tuner X (0-12 are used by swerve)
        public static final int HOPPER_MOTOR_CURRENT_LIMIT = 40;
        public static final double RETRACTED_POSITION = 0.0;
        public static final double EXTENDED_POSITION = 10.0;
        public static final double POSITION_TOLERANCE = 2.0;

        static final int HOPPER2_MOTOR_ID = 15; 
        public static final int HOPPER2_MOTOR_CURRENT_LIMIT = 40;
        public static final double RETRACTED_POSITION2 = 0.0;
        public static final double EXTENDED_POSITION2 = 10.0;
        public static final double POSITION_TOLERANCE2 = 2.0; // widened

        public static final double COAST_HOMING_DURATION_SEC = 1.0; // widened from 1.5 — give the spring more time to fully return

        public static final double SPRING_FEEDFORWARD_VOLTS_PER_ROTATION = 2.0; // TODO — extra holding volts scaled by current extension, approximates the return spring's increasing force

        public static final double STALL_CURRENT_THRESHOLD_AMPS = 30.0;
        public static final double STALL_VELOCITY_THRESHOLD_RPS = 0.5;
        public static final double STALL_DEBOUNCE_SEC = 0.25;

        public static final double MOTION_MAGIC_CRUISE_VELOCITY = 30.0; // rot/s
        public static final double MOTION_MAGIC_ACCELERATION = 60.0; // rot/s^2

    }

    public interface Shooter {
        static final int SHOOTER_MOTOR_ID = 16; // TODO confirm in Phoenix Tuner X (0-12 are used by swerve)
        //static final String CANBUS = "rio"; --changed to TunerConstants.kCANBus
        public static final int SHOOTER_MOTOR_CURRENT_LIMIT = 40;
    }
}
