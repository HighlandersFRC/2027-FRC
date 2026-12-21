package first.robot.subsystems.Drive;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import first.robot.tools.math.Vector;

abstract class DriveIO {
    abstract void init();

    abstract void teleopFieldCentric(Vector vector, double turnValue, double yawRadians);

    abstract void driveChoreoFieldRelative(ChassisVelocities fieldRelativeSpeeds, double yawRadians);

    abstract void driveChassisVelocities(ChassisVelocities speeds, double yawRadians);

    abstract void setDriveCurrentLimitAmps(double amps);

    abstract void periodic();

    abstract void setPose(Pose2d pose);

    abstract Pose2d getPose();

    abstract ChassisVelocities getChassisVelocities();

    abstract ChassisVelocities getWantedChassisVelocities();
}

