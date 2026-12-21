package first.robot;

public final class Constants {
    private Constants() {}

    public static final class OperatorConstants {
        public static final double LEFT_STICK_DEADZONE = 0.03;
        public static final double RIGHT_STICK_DEADZONE = 0.03;
    }

    public static final class Physical {
        public static final double WHEEL_DIAMETER = inchesToMeters(4);
        public static final double WHEEL_CIRCUMFERENCE = Math.PI * WHEEL_DIAMETER;
        public static final double WHEEL_ROTATION_PER_METER = 1.0 / WHEEL_CIRCUMFERENCE;
        public static final double TOP_SPEED = 4.54;
        public static final double ROBOT_LENGTH = inchesToMeters(32);
        public static final double ROBOT_WIDTH = inchesToMeters(26);
        public static final double MODULE_OFFSET = inchesToMeters(2.625);
        public static final double ROBOT_RADIUS = Math.hypot(ROBOT_LENGTH / 2 - MODULE_OFFSET,
                ROBOT_WIDTH / 2 - MODULE_OFFSET);

        public static final class Drive {
            public static final double AUTO_MAX_TRANSLATION_SPEED_METERS_PER_SECOND = TOP_SPEED * 0.90;
            public static final double AUTO_MAX_TRANSLATION_ACCELERATION_METERS_PER_SECOND_SQUARED = 14.92;
            public static final double AUTO_MAX_ANGULAR_SPEED_RADIANS_PER_SECOND = 4.0;
            public static final double AUTO_MAX_ANGULAR_ACCELERATION_RADIANS_PER_SECOND_SQUARED = 12.0;
            public static final double DEFAULT_DRIVE_CURRENT_LIMIT_AMPS = 80.0;
        }
    }

    public static final class Ratios {
        public static final class Drive {
            public static final double DRIVE_GEAR_RATIO = 6.03;
            public static final double STEER_GEAR_RATIO = 26.09;
        }
    }

    public static final class CANInfo {
        public static final String CANBUS_NAME = "Canivore";
        public static final com.ctre.phoenix6.CANBus CANBUS = new com.ctre.phoenix6.CANBus(CANBUS_NAME);
        public static final int PIGEON_ID = 0;
        public static final int FRONT_RIGHT_DRIVE_MOTOR_ID = 1;
        public static final int FRONT_RIGHT_ANGLE_MOTOR_ID = 2;
        public static final int FRONT_LEFT_DRIVE_MOTOR_ID = 3;
        public static final int FRONT_LEFT_ANGLE_MOTOR_ID = 4;
        public static final int BACK_LEFT_DRIVE_MOTOR_ID = 5;
        public static final int BACK_LEFT_ANGLE_MOTOR_ID = 6;
        public static final int BACK_RIGHT_DRIVE_MOTOR_ID = 7;
        public static final int BACK_RIGHT_ANGLE_MOTOR_ID = 8;
        public static final int FRONT_RIGHT_MODULE_CANCODER_ID = 1;
        public static final int FRONT_LEFT_MODULE_CANCODER_ID = 2;
        public static final int BACK_LEFT_MODULE_CANCODER_ID = 3;
        public static final int BACK_RIGHT_MODULE_CANCODER_ID = 4;
    }

    public static final class Pigeon {
        public static final double MOUNT_POSE_YAW = 98.95861053466797;
        public static final double MOUNT_POSE_PITCH = -0.6399763226509094;
        public static final double MOUNT_POSE_ROLL = 179.0287628173828;
    }

    public static final class Field {
        public static final double FIELD_LENGTH_METERS = 0.0;
        public static final double FIELD_WIDTH_METERS = 0.0;
        public static final boolean ENABLE_ALLIANCE_FLIP = false;
    }

    public static double inchesToMeters(double inches) { return inches * 0.0254; }
    public static double rotationsToRadians(double rotations) { return rotations * 2 * Math.PI; }
    public static double radiansToRotations(double radians) { return radians / (2 * Math.PI); }
    public static double angleToUnitVectorI(double radians) { return Math.cos(radians); }
    public static double angleToUnitVectorJ(double radians) { return Math.sin(radians); }
}
