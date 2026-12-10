package frc.robot;

public class Constants {
    public static class Controllers {
        // Driver and Operator Controller
        public static final int DRIVER_PORT = 0;

        // Controller
        public static final double DEADBAND = 0.08;
    }

    public static final class IntakeRack {
        public static final int LEADER_MOTOR_ID = 25;   // TODO confirm CAN ID in Phoenix Tuner X (0-12 are used by swerve)
        public static final int FOLLOWER_MOTOR_ID = 26; // TODO confirm CAN ID in Phoenix Tuner X (0-12 are used by swerve)
        public static final boolean OPPOSE_FOLLOWER = true;

        public static final double STATOR_CURRENT_LIMIT_AMPS = 40.0;
        public static final double SUPPLY_CURRENT_LIMIT_AMPS = 40.0;

        public static final double RETRACTED_POSITION_ROT = 0.0;
        public static final double EXTENDED_POSITION_ROT = 5.0; // TODO tune on robot
        public static final double POSITION_TOLERANCE_ROT = 0.25;
        public static final double TIMEOUT_SEC = 2.5;

        public static final double MOTION_MAGIC_CRUISE_VELOCITY = 20.0; // rot/s
        public static final double MOTION_MAGIC_ACCELERATION = 40.0;    // rot/s^2
        public static final double KP = 2.0;                            // TODO tune on robot
        public static final double KD = 0.0;

        public static final double CAN_CONFIG_TIMEOUT_SEC = 0.05;
    }

    public static final class IntakeRoller {
        public static final int MOTOR_ID = 23; // TODO confirm CAN ID in Phoenix Tuner X (0-12 are used by swerve)

        // Conservative limits for Kraken X44
        public static final double STATOR_CURRENT_LIMIT_AMPS = 35.0;
        public static final double SUPPLY_CURRENT_LIMIT_AMPS = 30.0;

        public static final double IN_SPEED_PCT = 50.0;  // 0-100%, TODO tune on robot
        public static final double OUT_SPEED_PCT = 50.0; // 0-100%, TODO tune on robot

        public static final double CAN_CONFIG_TIMEOUT_SEC = 0.05;
    }
}
