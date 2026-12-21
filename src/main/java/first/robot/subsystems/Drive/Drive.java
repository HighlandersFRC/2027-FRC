package first.robot.subsystems.Drive;

import org.littletonrobotics.junction.Logger;

import first.robot.auto.SwerveSample;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.framework.RobotBase;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.Tunables;
import org.wpilib.system.Timer;
import org.wpilib.command2.SubsystemBase;
import first.robot.Constants;
import first.robot.OI;
import first.robot.tools.logging.TunableNumber;
import first.robot.tools.math.Vector;

public class Drive extends SubsystemBase {

    DriveIO io;
    private final Field2d field = new Field2d();
    private final PIDController xController = new PIDController(2.63, 0.0, 0.0);
    private final PIDController yController = new PIDController(2.63, 0.0, 0.0);
    private final PIDController headingController = new PIDController(0.85, 0.0, 0.167); // 3.67, 0.05, 0.8
    private final SlewRateLimiter autoTurnSlewRateLimiter = new SlewRateLimiter(
            Constants.Physical.Drive.AUTO_MAX_ANGULAR_ACCELERATION_RADIANS_PER_SECOND_SQUARED);
    private final SlewRateLimiter autoSpeedScaleLimiter = new SlewRateLimiter(2.0);
    private boolean autoTurnSlewRateLimiterPrimed;
    private ChassisVelocities previousAutoFieldSpeeds = new ChassisVelocities();
    private double lastAutoSpeedTimestampSeconds;
    private final TunableNumber headingP = new TunableNumber("Drive/Heading kP", 0.85);
    private final TunableNumber headingI = new TunableNumber("Drive/Heading kI", 0.0);
    private final TunableNumber headingD = new TunableNumber("Drive/Heading kD", 0.167);
    private final TunableNumber defaultDriveCurrentLimitAmps = new TunableNumber(
            "Drive/Default Current Limit Amps",
            Constants.Physical.Drive.DEFAULT_DRIVE_CURRENT_LIMIT_AMPS);
    private DriveState wantedState = DriveState.IDLE;
    private DriveState systemState = DriveState.IDLE;
    private boolean autonomousPathPaused;
    private double autonomousPathPauseUntilSeconds = Double.NEGATIVE_INFINITY;

    public enum DriveState { IDLE, DEFAULT }

    public Drive() {
        if (RobotBase.isReal()) {
            io = new DriveIOComp();
        } else {
            io = new DriveIOSim();
        }

        headingController.enableContinuousInput(-Math.PI, Math.PI);

        Tunables.publish("Field", field);
    }

    public void setWantedState(DriveState state) {
        this.wantedState = state;
    }

    public void setAutonomousPathPaused(boolean paused) {
        autonomousPathPaused = paused;
        autonomousPathPauseUntilSeconds = Double.NEGATIVE_INFINITY;
    }

    public void pauseAutonomousPathFor(double durationSeconds) {
        autonomousPathPaused = true;
        autonomousPathPauseUntilSeconds = Timer.getTimestamp() + Math.max(0.0, durationSeconds);
    }

    public boolean isAutonomousPathPaused() {
        if (autonomousPathPaused
                && Double.isFinite(autonomousPathPauseUntilSeconds)
                && Timer.getTimestamp() >= autonomousPathPauseUntilSeconds) {
            setAutonomousPathPaused(false);
        }
        return autonomousPathPaused;
    }

    public void resetTrajectoryControllers() {
        setAutonomousPathPaused(false);
        xController.reset();
        yController.reset();
        headingController.reset();
        autoTurnSlewRateLimiter.reset(0.0);
        autoSpeedScaleLimiter.reset(1.0);
        autoTurnSlewRateLimiterPrimed = false;
        previousAutoFieldSpeeds = new ChassisVelocities();
        lastAutoSpeedTimestampSeconds = Timer.getTimestamp();
    }

    public void followTrajectory(SwerveSample sample) {
        followTrajectory(sample, 1.0);
    }

    public void followTrajectory(SwerveSample sample, double feedforwardScale) {
        followTrajectory(
                sample,
                feedforwardScale,
                Constants.Physical.Drive.AUTO_MAX_TRANSLATION_SPEED_METERS_PER_SECOND);
    }

    public void followTrajectory(
            SwerveSample sample,
            double feedforwardScale,
            double maxTranslationSpeedMetersPerSecond) {
        Pose2d currentPose = getPose();
        double safeFeedforwardScale = Math.clamp(feedforwardScale, 0.0, 1.0);

        double xFeedback = xController.calculate(currentPose.getX(), sample.x);
        double yFeedback = yController.calculate(currentPose.getY(), sample.y);
        double headingFeedback = headingController.calculate(
                currentPose.getRotation().getRadians(),
                sample.heading);
        double rawOmega = sample.omega * safeFeedforwardScale + headingFeedback;
        double limitedOmega = Math.clamp(
                rawOmega,
                -Constants.Physical.Drive.AUTO_MAX_ANGULAR_SPEED_RADIANS_PER_SECOND,
                Constants.Physical.Drive.AUTO_MAX_ANGULAR_SPEED_RADIANS_PER_SECOND);
        if (!autoTurnSlewRateLimiterPrimed) {
            autoTurnSlewRateLimiter.reset(limitedOmega);
            autoTurnSlewRateLimiterPrimed = true;
        }
        double smoothedOmega = autoTurnSlewRateLimiter.calculate(limitedOmega);

        ChassisVelocities requestedFieldRelativeSpeeds = limitAutoVelocity(
                new ChassisVelocities(
                        sample.vx * safeFeedforwardScale + xFeedback,
                        sample.vy * safeFeedforwardScale + yFeedback,
                        smoothedOmega),
                maxTranslationSpeedMetersPerSecond);
        ChassisVelocities unscaledFieldRelativeSpeeds = limitAutoTranslationAcceleration(
                requestedFieldRelativeSpeeds);
        double autoSpeedScale = autoSpeedScaleLimiter.calculate(getAutoSpeedScale());
        ChassisVelocities fieldRelativeSpeeds = new ChassisVelocities(
                unscaledFieldRelativeSpeeds.vx * autoSpeedScale,
                unscaledFieldRelativeSpeeds.vy * autoSpeedScale,
                unscaledFieldRelativeSpeeds.omega * autoSpeedScale);

        Logger.recordOutput("Auto/CurrentPose", currentPose);
        Logger.recordOutput("Auto/TargetPose", sample.getPose());
        Logger.recordOutput("Auto/TargetFieldSpeeds", fieldRelativeSpeeds);
        Logger.recordOutput("Auto/TranslationSpeedLimitMetersPerSecond", maxTranslationSpeedMetersPerSecond);
        Logger.recordOutput("Auto/ErrorX", sample.x - currentPose.getX());
        Logger.recordOutput("Auto/ErrorY", sample.y - currentPose.getY());
        Logger.recordOutput("Auto/ErrorHeadingRadians",
                MathUtil.angleModulus(sample.heading - currentPose.getRotation().getRadians()));

        driveChoreoFieldRelative(fieldRelativeSpeeds);
    }

    private ChassisVelocities limitAutoVelocity(
            ChassisVelocities desiredSpeeds,
            double requestedMaxTranslationSpeedMetersPerSecond) {
        Translation2d desiredTranslation = new Translation2d(
                desiredSpeeds.vx,
                desiredSpeeds.vy);
        double maxTranslationSpeed = Math.clamp(
                requestedMaxTranslationSpeedMetersPerSecond,
                0.0,
                Constants.Physical.Drive.AUTO_MAX_TRANSLATION_SPEED_METERS_PER_SECOND);
        if (desiredTranslation.getNorm() > maxTranslationSpeed) {
            desiredTranslation = desiredTranslation.div(desiredTranslation.getNorm()).times(maxTranslationSpeed);
        }

        return new ChassisVelocities(
                desiredTranslation.getX(),
                desiredTranslation.getY(),
                Math.clamp(
                        desiredSpeeds.omega,
                        -Constants.Physical.Drive.AUTO_MAX_ANGULAR_SPEED_RADIANS_PER_SECOND,
                        Constants.Physical.Drive.AUTO_MAX_ANGULAR_SPEED_RADIANS_PER_SECOND));
    }

    private ChassisVelocities limitAutoTranslationAcceleration(ChassisVelocities desiredSpeeds) {
        double nowSeconds = Timer.getTimestamp();
        double dtSeconds = Math.clamp(nowSeconds - lastAutoSpeedTimestampSeconds, 0.0, 0.1);
        lastAutoSpeedTimestampSeconds = nowSeconds;

        Translation2d previousTranslation = new Translation2d(
                previousAutoFieldSpeeds.vx,
                previousAutoFieldSpeeds.vy);
        Translation2d desiredTranslation = new Translation2d(
                desiredSpeeds.vx,
                desiredSpeeds.vy);
        Translation2d delta = desiredTranslation.minus(previousTranslation);
        double maxDelta = Constants.Physical.Drive.AUTO_MAX_TRANSLATION_ACCELERATION_METERS_PER_SECOND_SQUARED
                * dtSeconds;
        if (delta.getNorm() > maxDelta && maxDelta > 0.0) {
            desiredTranslation = previousTranslation.plus(delta.div(delta.getNorm()).times(maxDelta));
        }

        previousAutoFieldSpeeds = new ChassisVelocities(
                desiredTranslation.getX(),
                desiredTranslation.getY(),
                desiredSpeeds.omega);
        return previousAutoFieldSpeeds;
    }

    public void stop() {
        driveChassisVelocities(new ChassisVelocities());
    }

    private void driveChoreoFieldRelative(ChassisVelocities speeds) {
        io.driveChoreoFieldRelative(
                speeds,
                getPose().getRotation().getRadians());
    }

    public void driveFieldRelative(ChassisVelocities speeds) {
        driveChoreoFieldRelative(speeds);
    }

    public void driveChassisVelocities(
            ChassisVelocities speeds) {
        io.driveChassisVelocities(
                speeds,
                getPose().getRotation().getRadians());
    }

    public Pose2d getPose() {
        return io.getPose();
    }

    public void setPose(Pose2d pose) {
        io.setPose(pose);
    }

    public Pose2d getPoseWithYaw(double yawDegrees) {
        return new Pose2d(
                getPose().getTranslation(),
                Rotation2d.fromDegrees(yawDegrees));
    }

    public void teleopFieldCentric() {
        double oiRX = OI.getDriverRightX() * 0.9;
        double oiLX = OI.getDriverLeftX();
        double oiLY = OI.getDriverLeftY();

        double originalX = -(Math.copySign(oiLY * oiLY, oiLY));
        double originalY = -(Math.copySign(oiLX * oiLX, oiLX));

        double turn = 2 * Math.PI * oiRX;
        if (Math.abs(turn) < 0.05) {
            turn = 0.0;
        }
        double translationMagnitude = Math.hypot(oiLX, oiLY);
        if (translationMagnitude < 0.05) {
            turn *= 0.5;
        }

        double xSpeed = getAdjustedX(originalX, originalY) * Constants.Physical.TOP_SPEED;
        double ySpeed = getAdjustedY(originalX, originalY) * Constants.Physical.TOP_SPEED;

        Vector vector = new Vector(xSpeed, ySpeed);

        if (OI.isRedSide()) {
            vector.i = -xSpeed;
            vector.j = -ySpeed;
        }

        io.teleopFieldCentric(
                vector,
                turn,
                getPose().getRotation().getRadians());
    }

    private double getAdjustedY(double originalX, double originalY) {
        return originalY * Math.sqrt(1 - (originalX * originalX) / 2.0);
    }

    private double getAdjustedX(double originalX, double originalY) {
        return originalX * Math.sqrt(1 - (originalY * originalY) / 2.0);
    }

    @Override
    public void periodic() {
        systemState = wantedState;
        updateHeadingControllers();
        double driveCurrentLimitAmps = getDriveCurrentLimitAmps();
        io.setDriveCurrentLimitAmps(driveCurrentLimitAmps);
        io.periodic();
        field.setRobotPose(getPose());
        Logger.recordOutput("Drive/Current Limit Amps", driveCurrentLimitAmps);
        Logger.recordOutput("States/Drive State", systemState);
        Logger.recordOutput("Auto/PathPaused", isAutonomousPathPaused());
    }

    public ChassisVelocities getChassisVelocities() {
        return io.getChassisVelocities();
    }

    public ChassisVelocities getWantedChassisVelocities() {
        return io.getWantedChassisVelocities();
    }

    private double getDriveCurrentLimitAmps() {
        return Math.max(0.0, defaultDriveCurrentLimitAmps.get());
    }

    private double getAutoSpeedScale() {
        return 1.0;
    }
    private void updateHeadingControllers() {
        if (headingP.changed() || headingI.changed() || headingD.changed()) {
            headingController.setPID(headingP.get(), headingI.get(), headingD.get());
        }

    }
}
