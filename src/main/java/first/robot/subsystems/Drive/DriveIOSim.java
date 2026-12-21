package first.robot.subsystems.Drive;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;
import first.robot.RobotState;
import first.robot.tools.math.Vector;

public class DriveIOSim extends DriveIO {
    private ChassisVelocities wantedChassisVelocities = new ChassisVelocities();
    private ChassisVelocities wantedFieldRelativeSpeeds = new ChassisVelocities();
    private ChassisVelocities measuredChassisVelocities = new ChassisVelocities();
    private ChassisVelocities measuredFieldRelativeSpeeds = new ChassisVelocities();
    private double lastTimestampSeconds = Timer.getTimestamp();

    @Override
    void init() {
    }

    @Override
    void teleopFieldCentric(Vector vector, double turnValue, double yawRadians) {
        wantedFieldRelativeSpeeds = new ChassisVelocities(vector.i, -vector.j, -turnValue / first.robot.Constants.Physical.ROBOT_RADIUS);
        wantedChassisVelocities = wantedFieldRelativeSpeeds.toRobotRelative(Rotation2d.fromRadians(yawRadians));
    }

    @Override
    void driveChoreoFieldRelative(ChassisVelocities fieldRelativeSpeeds, double yawRadians) {
        wantedFieldRelativeSpeeds = fieldRelativeSpeeds;
        wantedChassisVelocities = fieldRelativeSpeeds.toRobotRelative(Rotation2d.fromRadians(yawRadians));
    }

    @Override
    void periodic() {
        RobotState robotState = RobotState.getInstance();
        double timestampSeconds = Timer.getTimestamp();
        double dtSeconds = timestampSeconds - lastTimestampSeconds;
        lastTimestampSeconds = timestampSeconds;
        measuredChassisVelocities = wantedChassisVelocities;
        measuredFieldRelativeSpeeds = wantedFieldRelativeSpeeds;
        Pose2d currentPose = robotState.getEstimatedPose();
        robotState.setPose(new Pose2d(
                currentPose.getX() + measuredFieldRelativeSpeeds.vx * dtSeconds,
                currentPose.getY() + measuredFieldRelativeSpeeds.vy * dtSeconds,
                currentPose.getRotation().plus(
                        Rotation2d.fromRadians(measuredChassisVelocities.omega * dtSeconds))));
        robotState.setRobotVelocity(measuredChassisVelocities);
        robotState.setRobotSetpointVelocity(wantedChassisVelocities);

        Logger.recordOutput("Drive/OdometryPose", robotState.getOdometryPose());
        Logger.recordOutput("Drive/EstimatedPose", robotState.getEstimatedPose());
        Logger.recordOutput("Drive/EstimatedRotation", robotState.getRotation());
        Logger.recordOutput("Drive/MeasuredChassisVelocities", measuredChassisVelocities);
        Logger.recordOutput("Drive/WantedChassisVelocities", wantedChassisVelocities);
    }

    @Override
    void setPose(Pose2d pose) {
        RobotState.getInstance().setPose(pose);
    }

    @Override
    Pose2d getPose() {
        return RobotState.getInstance().getEstimatedPose();
    }

    @Override
    ChassisVelocities getChassisVelocities() {
        return measuredChassisVelocities;
    }

    @Override
    public void driveChassisVelocities(
            ChassisVelocities speeds,
            double yawRadians) {

        wantedChassisVelocities = speeds;
        wantedFieldRelativeSpeeds = speeds.toFieldRelative(Rotation2d.fromRadians(yawRadians));
    }

    @Override
    void setDriveCurrentLimitAmps(double amps) {
    }

    @Override
    ChassisVelocities getWantedChassisVelocities() {
        return wantedChassisVelocities;
    }
}
