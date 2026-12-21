package first.robot.subsystems.Drive;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.system.Timer;
import first.robot.Constants;
import first.robot.RobotState;
import first.robot.tools.math.Vector;
import java.util.Optional;

public class DriveIOComp extends DriveIO {
  private final TalonFX frontRightDriveMotor = new TalonFX(Constants.CANInfo.FRONT_RIGHT_DRIVE_MOTOR_ID,
      Constants.CANInfo.CANBUS);
  private final TalonFX frontRightAngleMotor = new TalonFX(Constants.CANInfo.FRONT_RIGHT_ANGLE_MOTOR_ID,
      Constants.CANInfo.CANBUS);
  private final TalonFX frontLeftDriveMotor = new TalonFX(Constants.CANInfo.FRONT_LEFT_DRIVE_MOTOR_ID,
      Constants.CANInfo.CANBUS);
  private final TalonFX frontLeftAngleMotor = new TalonFX(Constants.CANInfo.FRONT_LEFT_ANGLE_MOTOR_ID,
      Constants.CANInfo.CANBUS);
  private final TalonFX backLeftDriveMotor = new TalonFX(Constants.CANInfo.BACK_LEFT_DRIVE_MOTOR_ID,
      Constants.CANInfo.CANBUS);
  private final TalonFX backLeftAngleMotor = new TalonFX(Constants.CANInfo.BACK_LEFT_ANGLE_MOTOR_ID,
      Constants.CANInfo.CANBUS);
  private final TalonFX backRightDriveMotor = new TalonFX(Constants.CANInfo.BACK_RIGHT_DRIVE_MOTOR_ID,
      Constants.CANInfo.CANBUS);
  private final TalonFX backRightAngleMotor = new TalonFX(Constants.CANInfo.BACK_RIGHT_ANGLE_MOTOR_ID,
      Constants.CANInfo.CANBUS);

  private final CANcoder frontRightCanCoder = new CANcoder(Constants.CANInfo.FRONT_RIGHT_MODULE_CANCODER_ID,
      Constants.CANInfo.CANBUS);
  private final CANcoder frontLeftCanCoder = new CANcoder(Constants.CANInfo.FRONT_LEFT_MODULE_CANCODER_ID,
      Constants.CANInfo.CANBUS);
  private final CANcoder backLeftCanCoder = new CANcoder(Constants.CANInfo.BACK_LEFT_MODULE_CANCODER_ID,
      Constants.CANInfo.CANBUS);
  private final CANcoder backRightCanCoder = new CANcoder(Constants.CANInfo.BACK_RIGHT_MODULE_CANCODER_ID,
      Constants.CANInfo.CANBUS);

  private final SwerveModule frontRight = new SwerveModule(1, frontRightAngleMotor, frontRightDriveMotor,
      frontRightCanCoder);
  private final SwerveModule frontLeft = new SwerveModule(2, frontLeftAngleMotor, frontLeftDriveMotor,
      frontLeftCanCoder);
  private final SwerveModule backLeft = new SwerveModule(3, backLeftAngleMotor, backLeftDriveMotor, backLeftCanCoder);
  private final SwerveModule backRight = new SwerveModule(4, backRightAngleMotor, backRightDriveMotor,
      backRightCanCoder);

  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(DriveConstants.moduleTranslations);
  private ChassisVelocities wantedChassisVelocities = new ChassisVelocities();
  private ChassisVelocities measuredChassisVelocities = new ChassisVelocities();
  private final SwerveModulePosition[] lastAcceptedOdometryPositions = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
  };
  private Rotation2d lastAcceptedYaw = Rotation2d.ZERO;
  private boolean hasAcceptedOdometrySample;

  public DriveIOComp() {
    new Peripherals();
    init();
  }

  @Override
  public void init() {
    frontLeft.init();
    frontRight.init();
    backLeft.init();
    backRight.init();
  }

  @Override
  public void teleopFieldCentric(Vector vector, double turnValue, double yawRadians) {
    wantedChassisVelocities = kinematics.toChassisVelocities(
        frontLeft.getRequestedState(vector, turnValue, yawRadians),
        frontRight.getRequestedState(vector, turnValue, yawRadians),
        backLeft.getRequestedState(vector, turnValue, yawRadians),
        backRight.getRequestedState(vector, turnValue, yawRadians));

    frontLeft.drive(vector, turnValue, yawRadians);
    frontRight.drive(vector, turnValue, yawRadians);
    backLeft.drive(vector, turnValue, yawRadians);
    backRight.drive(vector, turnValue, yawRadians);
  }

  @Override
  public void driveChoreoFieldRelative(ChassisVelocities fieldRelativeSpeeds, double yawRadians) {
    wantedChassisVelocities = fieldRelativeSpeeds.toRobotRelative(Rotation2d.fromRadians(yawRadians));

    Vector moduleFrameVelocity = new Vector(
        fieldRelativeSpeeds.vx,
        -fieldRelativeSpeeds.vy);
    double moduleOmegaRadiansPerSecond = -fieldRelativeSpeeds.omega;

    frontLeft.drive(
        moduleFrameVelocity,
        getModuleTurnSpeedMetersPerSecond(moduleOmegaRadiansPerSecond, DriveConstants.frontLeftModuleTranslation),
        yawRadians);

    frontRight.drive(
        moduleFrameVelocity,
        getModuleTurnSpeedMetersPerSecond(moduleOmegaRadiansPerSecond, DriveConstants.frontRightModuleTranslation),
        yawRadians);

    backLeft.drive(
        moduleFrameVelocity,
        getModuleTurnSpeedMetersPerSecond(moduleOmegaRadiansPerSecond, DriveConstants.backLeftModuleTranslation),
        yawRadians);

    backRight.drive(
        moduleFrameVelocity,
        getModuleTurnSpeedMetersPerSecond(moduleOmegaRadiansPerSecond, DriveConstants.backRightModuleTranslation),
        yawRadians);
  }

  @Override
  public void periodic() {
    updateWheelOdometry();
    updateMeasuredSpeeds();

    RobotState.getInstance().setRobotVelocity(measuredChassisVelocities);
    RobotState.getInstance().setRobotSetpointVelocity(wantedChassisVelocities);
    logDriveState();
  }

  @Override
  public void setPose(Pose2d pose) {
    SwerveModulePosition[] modulePositions = getModulePositions();
    Rotation2d yaw = getYaw();
    RobotState.getInstance().setPose(pose, modulePositions, yaw);
    seedAcceptedOdometryState(modulePositions, yaw);
  }

  @Override
  public Pose2d getPose() {
    return RobotState.getInstance().getEstimatedPose();
  }

  @Override
  public ChassisVelocities getChassisVelocities() {
    return measuredChassisVelocities;
  }

  @Override
  public void driveChassisVelocities(
      ChassisVelocities speeds,
      double yawRadians) {

    ChassisVelocities fieldRelativeSpeeds = speeds.toFieldRelative(Rotation2d.fromRadians(yawRadians));
    Vector vector = new Vector(
        fieldRelativeSpeeds.vx,
        -fieldRelativeSpeeds.vy);

    wantedChassisVelocities = speeds;

    frontLeft.drive(
        vector,
        getModuleTurnSpeedMetersPerSecond(-speeds.omega, DriveConstants.frontLeftModuleTranslation),
        yawRadians);

    frontRight.drive(
        vector,
        getModuleTurnSpeedMetersPerSecond(-speeds.omega, DriveConstants.frontRightModuleTranslation),
        yawRadians);

    backLeft.drive(
        vector,
        getModuleTurnSpeedMetersPerSecond(-speeds.omega, DriveConstants.backLeftModuleTranslation),
        yawRadians);

    backRight.drive(
        vector,
        getModuleTurnSpeedMetersPerSecond(-speeds.omega, DriveConstants.backRightModuleTranslation),
        yawRadians);
  }

  @Override
  public void setDriveCurrentLimitAmps(double amps) {
    frontLeft.setDriveCurrentLimitAmps(amps);
    frontRight.setDriveCurrentLimitAmps(amps);
    backLeft.setDriveCurrentLimitAmps(amps);
    backRight.setDriveCurrentLimitAmps(amps);
  }

  private double getModuleTurnSpeedMetersPerSecond(double omegaRadiansPerSecond, Translation2d moduleTranslation) {
    return omegaRadiansPerSecond * moduleTranslation.getNorm();
  }

  @Override
  public ChassisVelocities getWantedChassisVelocities() {
    return wantedChassisVelocities;
  }

  private void updateWheelOdometry() {
    SwerveModulePosition[] modulePositions = getModulePositions();
    Rotation2d yaw = getYaw();
    if (!validOdometrySample(modulePositions, yaw)) {
      return;
    }

    boolean acceptMotion = shouldAcceptOdometrySample(modulePositions, yaw);
    SwerveModulePosition[] odometryPositions = acceptMotion
        ? modulePositions
        : lastAcceptedOdometryPositions;
    Rotation2d odometryYaw = acceptMotion ? yaw : lastAcceptedYaw;
    double rollDegrees = Peripherals.pigeon.getRoll().getValueAsDouble();
    double pitchDegrees = Peripherals.pigeon.getPitch().getValueAsDouble();

    RobotState.getInstance().addOdometryObservation(new RobotState.OdometryObservation(
        Timer.getTimestamp(),
        odometryPositions,
        Double.isFinite(rollDegrees) ? Optional.of(Rotation2d.fromDegrees(rollDegrees)) : Optional.empty(),
        Double.isFinite(pitchDegrees) ? Optional.of(Rotation2d.fromDegrees(pitchDegrees)) : Optional.empty(),
        Optional.of(odometryYaw)));
    if (acceptMotion) {
      seedAcceptedOdometryState(modulePositions, yaw);
    }
  }

  private boolean shouldAcceptOdometrySample(SwerveModulePosition[] modulePositions, Rotation2d yaw) {
    if (!hasAcceptedOdometrySample) {
      return true;
    }

    double maxModuleDeltaMeters = 0.0;
    for (int i = 0; i < modulePositions.length; i++) {
      maxModuleDeltaMeters = Math.max(
          maxModuleDeltaMeters,
          Math.abs(modulePositions[i].distance - lastAcceptedOdometryPositions[i].distance));
    }
    double yawDeltaRadians = Math.abs(yaw.minus(lastAcceptedYaw).getRadians());
    return maxModuleDeltaMeters > DriveConstants.odometryTranslationDeadbandMeters
        || yawDeltaRadians > DriveConstants.odometryYawDeadbandRadians;
  }

  private boolean validOdometrySample(SwerveModulePosition[] modulePositions, Rotation2d yaw) {
    if (!Double.isFinite(yaw.getRadians())) {
      return false;
    }
    for (SwerveModulePosition modulePosition : modulePositions) {
      if (!Double.isFinite(modulePosition.distance)
          || !Double.isFinite(modulePosition.angle.getRadians())) {
        return false;
      }
    }
    return true;
  }

  private void seedAcceptedOdometryState(SwerveModulePosition[] modulePositions, Rotation2d yaw) {
    for (int i = 0; i < modulePositions.length; i++) {
      lastAcceptedOdometryPositions[i] = new SwerveModulePosition(
          modulePositions[i].distance,
          modulePositions[i].angle);
    }
    lastAcceptedYaw = yaw;
    hasAcceptedOdometrySample = true;
  }

  private void updateMeasuredSpeeds() {
    measuredChassisVelocities = kinematics.toChassisVelocities(frontLeft.getModuleState(), frontRight.getModuleState(),
        backLeft.getModuleState(), backRight.getModuleState());
  }

  private void logDriveState() {
    RobotState robotState = RobotState.getInstance();

    logHardware();
    Logger.recordOutput("Drive/OdometryPose", robotState.getOdometryPose());
    Logger.recordOutput("Drive/EstimatedPose", robotState.getEstimatedPose());
    Logger.recordOutput("Drive/EstimatedRotation", robotState.getRotation());
    Logger.recordOutput("Drive/MeasuredChassisVelocities", measuredChassisVelocities);
    Logger.recordOutput("Drive/WantedChassisVelocities", wantedChassisVelocities);
  }

  private void logHardware() {
    Logger.recordOutput(
        "Drive/FrontRight",
        frontRightDriveMotor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput(
        "Drive/FrontRightTurn",
        frontRightAngleMotor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput(
        "Drive/FrontLeft",
        frontLeftDriveMotor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput(
        "Drive/FrontLeftTurn",
        frontLeftAngleMotor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput(
        "Drive/BackLeft",
        backLeftDriveMotor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput(
        "Drive/BackLeftTurn",
        backLeftAngleMotor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput(
        "Drive/BackRight",
        backRightDriveMotor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput(
        "Drive/BackRightTurn",
        backRightAngleMotor.getSupplyCurrent().getValueAsDouble());

  }

  private Rotation2d getYaw() {
    return Rotation2d.fromDegrees(Peripherals.pigeon.getYaw().getValueAsDouble());
  }

  SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] { frontLeft.getModulePosition(), frontRight.getModulePosition(),
        backLeft.getModulePosition(), backRight.getModulePosition() };
  }
}

