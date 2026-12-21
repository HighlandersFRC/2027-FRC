// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.Drive;

import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;

import org.wpilib.command2.SubsystemBase;
import first.robot.Constants;

public class Peripherals extends SubsystemBase {
  public static Pigeon2 pigeon = new Pigeon2(Constants.CANInfo.PIGEON_ID, Constants.CANInfo.CANBUS);

  private final Pigeon2Configuration pigeonConfig = new Pigeon2Configuration();

  public Peripherals() {
        pigeonConfig.MountPose.MountPoseYaw = Constants.Pigeon.MOUNT_POSE_YAW;
        pigeonConfig.MountPose.MountPosePitch = Constants.Pigeon.MOUNT_POSE_PITCH;
        pigeonConfig.MountPose.MountPoseRoll = Constants.Pigeon.MOUNT_POSE_ROLL;

        pigeon.getConfigurator().apply(pigeonConfig);

        zeroYaw();
  }

  public void zeroYaw() {
    pigeon.setYaw(0);
  }

  public double getYawDegrees() {
    return pigeon.getYaw().getValueAsDouble();
  }

  public double getPitchDegrees() {
    return pigeonPitchDegrees();
  }

  public double getRollDegrees() {
    return pigeonRollDegrees();
  }

  /** Pigeon pitch in degrees, positive nose up. */
  public static double pigeonPitchDegrees() {
    return pigeon.getPitch().getValueAsDouble();
  }

  /** Pigeon roll in degrees, positive right side down. */
  public static double pigeonRollDegrees() {
    return pigeon.getRoll().getValueAsDouble();
  }

  /** Total tilt off level in degrees, pitch and roll combined. */
  public static double pigeonTiltDegrees() {
    double pitchDegrees = pigeonPitchDegrees();
    double rollDegrees = pigeonRollDegrees();
    if (!Double.isFinite(pitchDegrees) || !Double.isFinite(rollDegrees)) {
      return 0.0;
    }
    return Math.hypot(pitchDegrees, rollDegrees);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
