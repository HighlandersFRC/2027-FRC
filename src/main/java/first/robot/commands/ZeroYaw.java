// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package first.robot.commands;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.command2.Command;
import first.robot.subsystems.Drive.Drive;

public class ZeroYaw extends Command {
  private final Drive drive;

  /** Creates a new ZeroYaw. */
  public ZeroYaw(Drive drive) {
    this.drive = drive;
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    Pose2d currentPose = drive.getPose();
    drive.setPose(new Pose2d(currentPose.getTranslation(), Rotation2d.ZERO));
  }

  @Override
  public void execute() {
  }

  @Override
  public void end(boolean interrupted) {
  }

  @Override
  public boolean isFinished() {
    return true;
  }
}
