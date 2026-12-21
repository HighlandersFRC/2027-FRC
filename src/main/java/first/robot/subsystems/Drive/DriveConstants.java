package first.robot.subsystems.Drive;

import org.wpilib.math.geometry.Translation2d;
import first.robot.Constants;

public final class DriveConstants {
        public static final double moduleX = (Constants.Physical.ROBOT_LENGTH / 2.0) - Constants.Physical.MODULE_OFFSET;
        public static final double moduleY = (Constants.Physical.ROBOT_WIDTH / 2.0) - Constants.Physical.MODULE_OFFSET;

        public static final Translation2d frontLeftModuleTranslation = new Translation2d(moduleX, moduleY);
        public static final Translation2d frontRightModuleTranslation = new Translation2d(moduleX, -moduleY);
        public static final Translation2d backLeftModuleTranslation = new Translation2d(-moduleX, moduleY);
        public static final Translation2d backRightModuleTranslation = new Translation2d(-moduleX, -moduleY);

        public static final Translation2d[] moduleTranslations = new Translation2d[] {
                        frontLeftModuleTranslation,
                        frontRightModuleTranslation,
                        backLeftModuleTranslation,
                        backRightModuleTranslation
        };

        public static final double odometryTranslationDeadbandMeters = 5e-5;
        public static final double odometryYawDeadbandRadians = Math.toRadians(0.01);
        public static final double maxVisionTranslationInnovationMeters = 1.00;
        public static final double acceptedVisionObservationsForFullTrust = 10.0;
        public static final double maxAcceptedVisionStdDevReduction = 0.10;
        public static final double maxVisionInnovationStdDevIncrease = 0.20;
        public static final double visionTranslationStdDevMeters = 0.50;
        public static final double visionRotationStdDevRadians = Double.MAX_VALUE;

        private DriveConstants() {
        }
}
