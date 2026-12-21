package first.robot.subsystems.Drive;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.command2.SubsystemBase;
import first.robot.Constants;
import first.robot.tools.math.Vector;

public class SwerveModule extends SubsystemBase {

  private final TalonFX angleMotor;
  private final TalonFX driveMotor;
  private final CANcoder canCoder;
  private final double torqueAngle;
  private final TalonFXConfiguration driveConfig = new TalonFXConfiguration();
  private double driveCurrentLimitAmps = Constants.Physical.Drive.DEFAULT_DRIVE_CURRENT_LIMIT_AMPS;

  private final PositionTorqueCurrentFOC angleRequest = new PositionTorqueCurrentFOC(0);
  private final VelocityTorqueCurrentFOC driveRequest = new VelocityTorqueCurrentFOC(0);
  private final VelocityTorqueCurrentFOC stopRequest = new VelocityTorqueCurrentFOC(0);

  public SwerveModule(int moduleNumber, TalonFX angleMotor, TalonFX driveMotor, CANcoder canCoder) {
    this.angleMotor = angleMotor;
    this.driveMotor = driveMotor;
    this.canCoder = canCoder;

    var translation = switch (moduleNumber) {
      case 1 -> DriveConstants.frontRightModuleTranslation;
      case 2 -> DriveConstants.frontLeftModuleTranslation;
      case 3 -> DriveConstants.backLeftModuleTranslation;
      case 4 -> DriveConstants.backRightModuleTranslation;
      default -> throw new IllegalArgumentException("Invalid swerve module number: " + moduleNumber);
    };
    torqueAngle = Math.atan2(translation.getX(), translation.getY());
  }

  public void init() {
    TalonFXConfiguration angleConfig = new TalonFXConfiguration();

    angleConfig.Slot0.kP = 850.0;
    angleConfig.Slot0.kI = 0.0;
    angleConfig.Slot0.kD = 15.0;
    angleConfig.Slot1.kP = 3.0;
    angleConfig.Slot1.kI = 0.0;
    angleConfig.Slot1.kD = 0.0;
    angleConfig.TorqueCurrent.PeakForwardTorqueCurrent = 70;
    angleConfig.TorqueCurrent.PeakReverseTorqueCurrent = -70;
    angleConfig.CurrentLimits.StatorCurrentLimit = 70;
    angleConfig.CurrentLimits.SupplyCurrentLimit = 70;
    angleConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    angleConfig.ClosedLoopRamps.TorqueClosedLoopRampPeriod = 0.1;
    angleConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    angleConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    angleConfig.Feedback.FeedbackRemoteSensorID = canCoder.getDeviceID();
    angleConfig.Feedback.SensorToMechanismRatio = 1.0;
    angleConfig.Feedback.RotorToSensorRatio = Constants.Ratios.Drive.STEER_GEAR_RATIO;

    driveConfig.Slot0.kP = 8.0;
    driveConfig.Slot0.kI = 0.0;
    driveConfig.Slot0.kD = 0.0;
    driveConfig.Slot0.kV = 0.0;
    configureDriveCurrentLimit(Constants.Physical.Drive.DEFAULT_DRIVE_CURRENT_LIMIT_AMPS);
    driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    driveConfig.ClosedLoopRamps.TorqueClosedLoopRampPeriod = 0.1;
    driveConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    angleMotor.setPosition(canCoder.getAbsolutePosition().getValueAsDouble());
    driveMotor.setPosition(0.0);

    angleMotor.getConfigurator().apply(angleConfig);
    driveMotor.getConfigurator().apply(driveConfig);

    stopRequest.Slot = 1;
  }

  public void setDriveCurrentLimitAmps(double amps) {
    double clampedAmps = Math.max(0.0, amps);
    if (Math.abs(clampedAmps - driveCurrentLimitAmps) < 0.001) {
      return;
    }

    configureDriveCurrentLimit(clampedAmps);
    driveMotor.getConfigurator().apply(driveConfig);
  }

  private void configureDriveCurrentLimit(double amps) {
    driveCurrentLimitAmps = amps;
    driveConfig.TorqueCurrent.PeakForwardTorqueCurrent = amps;
    driveConfig.TorqueCurrent.PeakReverseTorqueCurrent = -amps;
    driveConfig.CurrentLimits.StatorCurrentLimit = amps;
    driveConfig.CurrentLimits.SupplyCurrentLimit = amps;
  }

  public void drive(Vector vector, double turnValue, double yawRadians) {
    if (Math.abs(vector.i) < 0.001 && Math.abs(vector.j) < 0.001 && Math.abs(turnValue) < 0.01) {
      driveMotor.setControl(driveRequest.withVelocity(0.0));
      angleMotor.setControl(stopRequest.withVelocity(0.0));
      return;
    }

    SwerveModuleVelocity requestedState = getRequestedState(vector, turnValue, yawRadians);
    double finalAngleRadians = requestedState.angle.getRadians();
    double finalVelocity = requestedState.velocity;

    double currentAngleRadians = getWheelPosition();
    double wrappedCurrentAngleRadians = currentAngleRadians % (2.0 * Math.PI);

    double angleChoice1Radians = findClosestAngle(wrappedCurrentAngleRadians, finalAngleRadians);
    double angleChoice2Radians = findClosestAngle(wrappedCurrentAngleRadians, finalAngleRadians + Math.PI);

    double angleDifferenceRadians = Math.abs(wrappedCurrentAngleRadians - finalAngleRadians);
    double adjustedVelocity = Math.cos(angleDifferenceRadians) * mpsToRps(finalVelocity);

    if (Math.abs(angleChoice1Radians) <= Math.abs(angleChoice2Radians)) {
      setWheelPID(currentAngleRadians + angleChoice1Radians, adjustedVelocity);
    } else {
      setWheelPID(currentAngleRadians + angleChoice2Radians, adjustedVelocity);
    }
  }

  public SwerveModuleVelocity getRequestedState(Vector vector, double turnValue, double yawRadians) {
    double angleWantedRadians = Math.atan2(vector.j, vector.i);
    double wheelPower = Math.hypot(vector.i, vector.j);
    double angleWithYawRadians = angleWantedRadians + yawRadians;
    double x = wheelPower * Math.cos(angleWithYawRadians);
    double y = wheelPower * Math.sin(angleWithYawRadians);
    double turnX = turnValue * Constants.angleToUnitVectorI(torqueAngle());
    double turnY = turnValue * Constants.angleToUnitVectorJ(torqueAngle());
    double finalX = x + turnX;
    double finalY = y + turnY;
    return new SwerveModuleVelocity(
        Math.min(Math.hypot(finalX, finalY), Constants.Physical.TOP_SPEED),
        Rotation2d.fromRadians(-Math.atan2(finalY, finalX)));
  }

  private void setWheelPID(double angleRadians, double velocity) {
    angleMotor.setControl(angleRequest.withPosition(Constants.radiansToRotations(angleRadians)));
    driveMotor.setControl(driveRequest.withVelocity(wheelToDriveMotorRotations(velocity)));
  }

  private double torqueAngle() {
    return torqueAngle;
  }

  private double findClosestAngle(double angleARadians, double angleBRadians) {
    return org.wpilib.math.util.MathUtil.angleModulus(angleBRadians - angleARadians);
  }

  private double getWheelPosition() {
    // Phoenix's no-argument signal getter already refreshes the value.
    return Constants.rotationsToRadians(angleMotor.getPosition().getValueAsDouble());
  }

  public SwerveModulePosition getModulePosition() {
    return new SwerveModulePosition(getDriveDistanceMeters(), Rotation2d.fromRadians(getWheelPosition()));
  }

  public SwerveModuleVelocity getModuleState() {
    return new SwerveModuleVelocity(getDriveVelocityMetersPerSecond(), Rotation2d.fromRadians(getWheelPosition()));
  }

  private double getDriveDistanceMeters() {
    double motorRotations = driveMotor.getPosition().getValueAsDouble();
    double wheelRotations = motorRotations / Constants.Ratios.Drive.DRIVE_GEAR_RATIO;
    return wheelRotations / Constants.Physical.WHEEL_ROTATION_PER_METER;
  }

  private double getDriveVelocityMetersPerSecond() {
    double motorRotationsPerSecond = driveMotor.getVelocity().getValueAsDouble();
    double wheelRotationsPerSecond = motorRotationsPerSecond / Constants.Ratios.Drive.DRIVE_GEAR_RATIO;
    return wheelRotationsPerSecond / Constants.Physical.WHEEL_ROTATION_PER_METER;
  }

  public SwerveModulePosition getPosition() {
    double wheelRotations = driveMotor.getPosition().getValueAsDouble() / Constants.Ratios.Drive.DRIVE_GEAR_RATIO;
    double distanceMeters = wheelRotations / Constants.Physical.WHEEL_ROTATION_PER_METER;

    return new SwerveModulePosition(distanceMeters, Rotation2d.fromRadians(getWheelPosition()));
  }

  private double wheelToDriveMotorRotations(double rotations) {
    return rotations * Constants.Ratios.Drive.DRIVE_GEAR_RATIO;
  }

  private double mpsToRps(double mps) {
    return mps * Constants.Physical.WHEEL_ROTATION_PER_METER;
  }
}
