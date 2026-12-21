package first.robot;

import java.util.Optional;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.util.Nat;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import first.robot.subsystems.Drive.DriveConstants;

public class RobotState {
    private static final double poseBufferSizeSec = 2.0;
    private static final Matrix<N3, N1> odometryStateStdDevs = new Matrix<>(VecBuilder.fill(0.02, 0.02, 0.002));
    // private static final Matrix<N3, N1> odometryStateStdDevs = new
    // Matrix<>(VecBuilder.fill(0.003, 0.003, 0.002));

    private static RobotState instance;

    public static RobotState getInstance() {
        if (instance == null) {
            instance = new RobotState();
        }
        return instance;
    }

    private final TimeInterpolatableBuffer<Pose2d> poseBuffer = TimeInterpolatableBuffer
            .createBuffer(poseBufferSizeSec);
    private final TimeInterpolatableBuffer<Rotation3d> rotationBuffer = TimeInterpolatableBuffer
            .createBuffer(poseBufferSizeSec);
    private final Matrix<N3, N1> qStdDevs = new Matrix<>(Nat.N3(), Nat.N1());
    private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(DriveConstants.moduleTranslations);

    private Pose2d odometryPose = Pose2d.ZERO;
    private Pose2d estimatedPose = Pose2d.ZERO;
    private SwerveModulePosition[] lastWheelPositions = new SwerveModulePosition[] {
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition()
    };
    private Rotation2d gyroOffset = Rotation2d.ZERO;
    private ChassisVelocities robotVelocity = new ChassisVelocities();
    private ChassisVelocities robotSetpointVelocity = new ChassisVelocities();
    private boolean hasPoseReference;
    private long acceptedVisionObservations;
    private long rejectedVisionObservations;

    private RobotState() {
        updateOdometryStdDevs();
    }

    public synchronized Pose2d getOdometryPose() {
        return odometryPose;
    }

    public synchronized Pose2d getEstimatedPose() {
        return estimatedPose;
    }

    public synchronized Rotation2d getRotation() {
        return estimatedPose.getRotation();
    }

    public synchronized ChassisVelocities getRobotVelocity() {
        return robotVelocity;
    }

    public synchronized void setRobotVelocity(ChassisVelocities robotVelocity) {
        this.robotVelocity = robotVelocity;
    }

    public synchronized ChassisVelocities getRobotSetpointVelocity() {
        return robotSetpointVelocity;
    }

    public synchronized void setRobotSetpointVelocity(ChassisVelocities robotSetpointVelocity) {
        this.robotSetpointVelocity = robotSetpointVelocity;
    }

    public synchronized ChassisVelocities getFieldVelocity() {
        return robotVelocity.toFieldRelative(getRotation());
    }

    public synchronized ChassisVelocities getFieldSetpointVelocity() {
        return robotSetpointVelocity.toFieldRelative(getRotation());
    }

    public synchronized void resetPose(Pose2d pose) {
        resetPose(pose, lastWheelPositions, Optional.empty());
    }

    public synchronized void resetPose(Pose2d pose, SwerveModulePosition[] wheelPositions) {
        resetPose(pose, wheelPositions, Optional.empty());
    }

    public synchronized void resetPose(Pose2d pose, SwerveModulePosition[] wheelPositions,
            Optional<Rotation2d> yawMeasurement) {
        if (yawMeasurement.isPresent()) {
            Rotation2d yaw = yawMeasurement.get();
            Logger.recordOutput("Auto/firstyaw", yaw.getDegrees());
            Logger.recordOutput("Auto/Robostatefirstpose", pose);
            gyroOffset = pose.getRotation().minus(yaw);
        } else {

            gyroOffset = pose.getRotation().minus(odometryPose.getRotation().minus(gyroOffset));
        }
        estimatedPose = pose;
        odometryPose = pose;
        updateOdometryStdDevs();
        lastWheelPositions = copyWheelPositions(wheelPositions);
        poseBuffer.clear();
        rotationBuffer.clear();
        hasPoseReference = true;
    }

    public synchronized void setPose(Pose2d pose) {
        resetPose(pose);
    }

    public synchronized void setPose(Pose2d pose, SwerveModulePosition[] wheelPositions) {
        resetPose(pose, wheelPositions);
    }

    public synchronized void setPose(Pose2d pose, SwerveModulePosition[] wheelPositions, Rotation2d measuredYaw) {
        resetPose(pose, wheelPositions, Optional.of(measuredYaw));
    }

    public synchronized void setPose(Pose2d pose, Rotation2d measuredYaw) {
        resetPose(pose, lastWheelPositions, Optional.of(measuredYaw));
    }

    public synchronized void addOdometryObservation(OdometryObservation observation) {
        Optional<Rotation2d> roll = observation.roll();
        Optional<Rotation2d> pitch = observation.pitch();
        Optional<Rotation2d> yaw = observation.yaw();

        double tiltScale = 1.0;
        if (pitch.isPresent() && roll.isPresent()) {
            tiltScale = Math.max(0.0, pitch.get().getCos() * roll.get().getCos());
        }

        Twist2d twist = kinematics.toTwist2d(lastWheelPositions, observation.wheelPositions());
        if (tiltScale != 1.0) {
            twist = new Twist2d(twist.dx * tiltScale, twist.dy * tiltScale, twist.dtheta * tiltScale);
        }
        lastWheelPositions = copyWheelPositions(observation.wheelPositions());

        Pose2d lastOdometryPose = odometryPose;
        odometryPose = odometryPose.plus(twist.exp());

        if (yaw.isPresent()) {
            Rotation2d angle = yaw.get().plus(gyroOffset);
            odometryPose = new Pose2d(odometryPose.getTranslation(), angle);
        }

        poseBuffer.addSample(observation.timestamp(), odometryPose);

        addRotationSample(observation.timestamp(), roll, pitch, yaw);

        Twist2d finalTwist = new Transform2d(lastOdometryPose, odometryPose).log();
        estimatedPose = estimatedPose.plus(finalTwist.exp());
        updateOdometryStdDevs();
    }

    public synchronized void updateWheelOdometry(SwerveModulePosition[] wheelPositions, Rotation2d measuredYaw) {
        addOdometryObservation(new OdometryObservation(
                org.wpilib.system.Timer.getTimestamp(),
                wheelPositions,
                Optional.empty(),
                Optional.empty(),
                Optional.of(measuredYaw)));
    }

    public synchronized void addVisionObservation(VisionObservation observation) {
        Pose2d visionPose = observation.visionPose().toPose2d();
        if (!Double.isFinite(observation.timestamp())
                || !Double.isFinite(visionPose.getX())
                || !Double.isFinite(visionPose.getY())
                || !Double.isFinite(visionPose.getRotation().getRadians())
                || (visionPose.getX() == 0.0 && visionPose.getY() == 0.0
                        && visionPose.getRotation().getRadians() == 0.0)
                || !validVisionStdDevs(observation.stdDevs())) {
            rejectedVisionObservations++;
            return;
        }

        var poseSamples = poseBuffer.getInternalBuffer();
        /*
         * double observationTimestamp = observation.timestamp();
         * double oldestOdometryTimestamp = poseSamples.firstKey();
         * double newestOdometryTimestamp = poseSamples.lastKey();
         * double maxFutureToleranceSeconds = 0.05;
         * 
         * if (observationTimestamp < oldestOdometryTimestamp
         * || observationTimestamp > newestOdometryTimestamp +
         * maxFutureToleranceSeconds) {
         * rejectedVisionObservations++;
         * return;
         * }
         * 
         * double sampleTimestamp = Math.min(
         * observationTimestamp,
         * newestOdometryTimestamp);
         * 
         * Optional<Pose2d> sample =
         * poseBuffer.getSample(sampleTimestamp);
         */
        if (poseSamples.isEmpty()
                || observation.timestamp() < poseSamples.firstKey()
                || observation.timestamp() > poseSamples.lastKey()) {
            rejectedVisionObservations++;
            return;
        }

        Optional<Pose2d> sample = poseBuffer.getSample(observation.timestamp());
        if (sample.isEmpty()) {
            rejectedVisionObservations++;
            return;
        }
        Pose2d samplePose = sample.get();

        Transform2d sampleToOdometryTransform = new Transform2d(samplePose, odometryPose);
        Transform2d odometryToSampleTransform = new Transform2d(odometryPose, samplePose);
        Pose2d estimateAtTime = estimatedPose.plus(odometryToSampleTransform);
        double translationInnovationMeters = estimateAtTime.getTranslation().getDistance(visionPose.getTranslation());
        Logger.recordOutput("Vision/TranslationInnovationMeters", translationInnovationMeters);
        // if (hasPoseReference
        // && translationInnovationMeters >
        // DriveConstants.maxVisionTranslationInnovationMeters) {
        // rejectedVisionObservations++;
        // Logger.recordOutput("Vision/RejectedForInnovation", true);
        // logVisionObservationCounts();
        // return;
        // }
        Logger.recordOutput("Vision/RejectedForInnovation", false);

        double visionStdDevScalar = getVisionStdDevScalar(translationInnovationMeters);
        Logger.recordOutput("Vision/EffectiveStdDevScalar", visionStdDevScalar);

        Matrix<N3, N3> visionK = new Matrix<>(Nat.N3(), Nat.N3());
        for (int row = 0; row < 3; row++) {
            double stdDev = qStdDevs.get(row, 0);
            if (stdDev == 0.0) {
                visionK.set(row, row, 0.0);
            } else {
                double measurementVariance = square(observation.stdDevs().get(row, 0) * visionStdDevScalar);
                visionK.set(row, row, stdDev / (stdDev + Math.sqrt(stdDev * measurementVariance)));
            }
        }

        Transform2d transform = new Transform2d(estimateAtTime, visionPose);
        Matrix<N3, N1> kTimesTransform = visionK.times(VecBuilder.fill(
                transform.getX(),
                transform.getY(),
                transform.getRotation().getRadians()));

        Transform2d scaledTransform = new Transform2d(
                kTimesTransform.get(0, 0),
                kTimesTransform.get(1, 0),
                Rotation2d.fromRadians(kTimesTransform.get(2, 0)));

        estimatedPose = estimateAtTime.plus(scaledTransform).plus(sampleToOdometryTransform);
        acceptedVisionObservations++;
        logVisionObservationCounts();
    }

    public synchronized void addVisionPose(Pose2d visionPose, double timestampSeconds) {
        addVisionObservation(new VisionObservation(
                timestampSeconds,
                new Pose3d(visionPose),
                VecBuilder.fill(
                        DriveConstants.visionTranslationStdDevMeters,
                        DriveConstants.visionTranslationStdDevMeters,
                        DriveConstants.visionRotationStdDevRadians)));
    }

    public synchronized void addVisionPose(
            Pose2d visionPose,
            double timestampSeconds,
            double translationStdDevMeters,
            double rotationStdDevRadians) {
        addVisionObservation(new VisionObservation(
                timestampSeconds,
                new Pose3d(visionPose),
                VecBuilder.fill(translationStdDevMeters, translationStdDevMeters, rotationStdDevRadians)));
    }

    public synchronized Optional<Pose2d> getEstimatedPoseAtTimestamp(double timestamp) {
        Optional<Pose2d> oldOdometryPose = poseBuffer.getSample(timestamp);
        if (oldOdometryPose.isEmpty()) {
            return Optional.empty();
        }
        Pose2d sampledOdometryPose = oldOdometryPose.get();
        return Optional.of(estimatedPose.transformBy(new Transform2d(odometryPose, sampledOdometryPose)));
    }

    public synchronized Optional<Rotation3d> getEstimatedRotation3dAtTimestamp(double timestamp) {
        return rotationBuffer.getSample(timestamp);
    }

    public record OdometryObservation(
            double timestamp,
            SwerveModulePosition[] wheelPositions,
            Optional<Rotation2d> roll,
            Optional<Rotation2d> pitch,
            Optional<Rotation2d> yaw) {
    }

    public record VisionObservation(double timestamp, Pose3d visionPose, Matrix<N3, N1> stdDevs) {
    }

    private SwerveModulePosition[] copyWheelPositions(SwerveModulePosition[] wheelPositions) {
        SwerveModulePosition[] copiedPositions = new SwerveModulePosition[wheelPositions.length];
        for (int i = 0; i < wheelPositions.length; i++) {
            copiedPositions[i] = new SwerveModulePosition(wheelPositions[i].distance, wheelPositions[i].angle);
        }
        return copiedPositions;
    }

    private void addRotationSample(
            double timestamp,
            Optional<Rotation2d> roll,
            Optional<Rotation2d> pitch,
            Optional<Rotation2d> yaw) {
        if (roll.isPresent() && pitch.isPresent() && yaw.isPresent()) {
            rotationBuffer.addSample(
                    timestamp,
                    new Rotation3d(
                            roll.get().getRadians(),
                            pitch.get().getRadians(),
                            yaw.get().getRadians()));
        }
    }

    private static double square(double value) {
        return value * value;
    }

    private void updateOdometryStdDevs() {
        for (int row = 0; row < 3; row++) {
            qStdDevs.set(row, 0, square(odometryStateStdDevs.get(row, 0)));
        }
    }
    private double getVisionStdDevScalar(double translationInnovationMeters) {
        double acceptedObservationRatio = Math.min(
                acceptedVisionObservations / DriveConstants.acceptedVisionObservationsForFullTrust,
                1.0);
        double acceptedObservationScalar = 1.0
                - DriveConstants.maxAcceptedVisionStdDevReduction * acceptedObservationRatio;
        double innovationRatio = Math.min(
                translationInnovationMeters / DriveConstants.maxVisionTranslationInnovationMeters,
                1.0);
        double innovationScalar = 1.0
                + DriveConstants.maxVisionInnovationStdDevIncrease * innovationRatio;
        Logger.recordOutput("Vision/AcceptedObservationStdDevScalar", acceptedObservationScalar);
        Logger.recordOutput("Vision/InnovationStdDevScalar", innovationScalar);
        return acceptedObservationScalar * innovationScalar;
    }

    private static boolean validVisionStdDevs(Matrix<N3, N1> stdDevs) {
        for (int row = 0; row < 3; row++) {
            double value = stdDevs.get(row, 0);
            if (Double.isNaN(value) || value < 0.0) {
                return false;
            }
        }
        return true;
    }

    private void logVisionObservationCounts() {
        Logger.recordOutput("Vision/AcceptedObservationCount", acceptedVisionObservations);
        Logger.recordOutput("Vision/RejectedObservationCount", rejectedVisionObservations);
    }
}
