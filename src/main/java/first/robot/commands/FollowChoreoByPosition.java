package first.robot.commands;

import first.robot.auto.ChoreoTrajectory;

import first.robot.auto.SwerveSample;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import first.robot.Constants;
import first.robot.subsystems.Drive.Drive;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

//For commands negative stops
public class FollowChoreoByPosition extends Command {
  private static final double ARC_SAMPLE_PERIOD_SECONDS = 0.02;
  private static final double LOOKAHEAD_METERS = 0.10;
  private static final double PROJECTION_SEARCH_BACKTRACK_METERS = 0.35;
  private static final double PROJECTION_SEARCH_FORWARD_METERS = 1.35;
  private static final double MAX_TARGET_BACKTRACK_METERS = 0.15;
  private static final double END_LOOKAHEAD_TAPER_DISTANCE_METERS = 0.75;
  private static final double FINAL_TARGET_CAPTURE_DISTANCE_METERS = 0.15;
  private static final double BRAKING_RESPONSE_TIME_SECONDS = 0.10;
  private static final double STOP_APPROACH_SPEED_SCALE = 0.75;
  private static final double TRAJECTORY_TRANSLATION_ACCELERATION_UTILIZATION = 0.50;
  private static final double STOP_BRAKING_ACCELERATION_UTILIZATION = 0.40;
  private static final double FINISH_TRANSLATION_TOLERANCE_METERS = 0.12;
  private static final double FINISH_TRANSLATION_SPEED_TOLERANCE_METERS_PER_SECOND = 0.15;
  private static final double FINISH_HEADING_TOLERANCE_RADIANS = Math.toRadians(4.0);
  private static final double FINISH_SETTLE_SECONDS = 0.10;
  private static final double MIN_DISTANCE_PATH_METERS = 1e-4;
  private static final double MAX_PROGRESS_DT_SECONDS = 0.10;
  private static final double PROGRESS_ADVANCE_MARGIN_METERS = 0.03;
  private static final double WAYPOINT_RELEASE_TOLERANCE_METERS = 0.03;
  private static final boolean ENABLE_WAYPOINT_GATES = true;

  private final String trajectoryName;
  private final Drive drive;
  private final Map<String, Supplier<Command>> namedCommands;
  private final BooleanSupplier mirrorLeftRightSupplier;
  private final ChoreoTrajectory trajectory;
  private final double trajectoryTimeScale;
  private final List<PathPoint> pathPoints;
  private final List<Double> waypointProgressMeters;
  private final List<PathEvent> pathEvents;
  private final Timer timer = new Timer();
  private final Timer finishSettleTimer = new Timer();

  private double pathProgressMeters;
  private int closestSegmentIndex;
  private int nextWaypointIndex;
  private int nextEventIndex;
  private double crossTrackErrorMeters;
  private boolean atFinishPose;
  private boolean warnedAllianceUnknown;
  private boolean mirrorLeftRight;
  private boolean flipForAlliance;
  private double lastExecuteTimestampSeconds;

  public FollowChoreoByPosition(
      String trajectoryName, Drive drive, Map<String, Supplier<Command>> namedCommands) {
    this(trajectoryName, drive, namedCommands, () -> false, ChoreoTrajectory.load(trajectoryName));
  }

  public FollowChoreoByPosition(
      String trajectoryName,
      Drive drive,
      Map<String, Supplier<Command>> namedCommands,
      BooleanSupplier mirrorLeftRightSupplier) {
    this(trajectoryName, drive, namedCommands, mirrorLeftRightSupplier, ChoreoTrajectory.load(trajectoryName));
  }

  public FollowChoreoByPosition(
      String trajectoryName,
      Drive drive,
      Map<String, Supplier<Command>> namedCommands,
      BooleanSupplier mirrorLeftRightSupplier,
      Optional<ChoreoTrajectory> loadedTrajectory) {
    this.trajectoryName = trajectoryName;
    this.drive = drive;
    this.namedCommands = namedCommands;
    this.mirrorLeftRightSupplier = mirrorLeftRightSupplier;
    this.trajectory = loadedTrajectory
        .orElse(new ChoreoTrajectory(List.of()));
    this.trajectoryTimeScale = calculateTrajectoryTimeScale();
    this.pathPoints = buildPathPoints();
    this.waypointProgressMeters = loadWaypointProgressMeters();
    this.pathEvents = loadPathEvents();

    if (loadedTrajectory.isEmpty() || trajectory.samples().isEmpty()) {
      DriverStationErrors.reportWarning(
          "Auto trajectory '" + trajectoryName + "' loaded with no samples. Expected file: "
              + getChoreoTrajectoryFile().getPath()
              + ". Available trajectories: " + String.join(", ", ChoreoTrajectory.availableNames()),
          false);
    }

    addRequirements(drive);
  }

  @Override
  public void initialize() {
    closestSegmentIndex = 0;
    pathProgressMeters = 0.0;
    nextEventIndex = 0;
    atFinishPose = false;
    warnedAllianceUnknown = false;
    mirrorLeftRight = Constants.Field.FIELD_WIDTH_METERS > 0 && mirrorLeftRightSupplier.getAsBoolean();
    flipForAlliance = shouldFlipForAlliance();
    finishSettleTimer.stop();
    finishSettleTimer.reset();

    boolean doFlip = flipForAlliance;
    Optional<SwerveSample> initialSample = trajectory.getInitialSample(doFlip)
        .map(this::applyLeftRightMirror);
    if (initialSample.isPresent()) {
      drive.setPose(initialSample.get().getPose());
    } else {
      DriverStationErrors.reportWarning(
          "Could not reset odometry for Choreo trajectory '" + trajectoryName + "'.",
          false);
    }

    drive.resetTrajectoryControllers();
    timer.restart();
    lastExecuteTimestampSeconds = Timer.getTimestamp();
    Logger.recordOutput("Auto/Mirror Left Right", mirrorLeftRight);
    Logger.recordOutput("Auto/PositionFollower/Trajectory", trajectoryName);
    Logger.recordOutput("Auto/PositionFollower/TrajectoryTimeScale", trajectoryTimeScale);
    Logger.recordOutput("Auto/PositionFollower/TotalPathLengthMeters", totalDistanceMeters());
    Logger.recordOutput("Auto/PositionFollower/WaypointGatesEnabled", ENABLE_WAYPOINT_GATES);
    Logger.recordOutput("Auto/PositionFollower/MirrorLeftRight", mirrorLeftRight);

    ProjectionResult initialProjection = projectPoseToPath(drive.getPose(), doFlip, true);
    pathProgressMeters = Math.clamp(initialProjection.progressMeters, 0.0, totalDistanceMeters());
    closestSegmentIndex = initialProjection.segmentIndex;
    crossTrackErrorMeters = initialProjection.crossTrackErrorMeters;
    nextWaypointIndex = getNextWaypointIndex(pathProgressMeters);
  }

  @Override
  public void execute() {
    if (trajectory.samples().isEmpty() || pathPoints.isEmpty()) {
      return;
    }

    boolean doFlip = flipForAlliance;
    Pose2d currentPose = drive.getPose();
    double nowSeconds = Timer.getTimestamp();
    double dtSeconds = Math.clamp(
        nowSeconds - lastExecuteTimestampSeconds,
        0.0,
        MAX_PROGRESS_DT_SECONDS);
    lastExecuteTimestampSeconds = nowSeconds;
    ProjectionResult projection;
    double targetProgressMeters;
    double targetTimeSeconds;
    double scheduledProgressMeters;
    double lookaheadLimitProgressMeters;
    double minimumTargetProgressMeters;
    if (drive.isAutonomousPathPaused()) {
      timer.stop();
      drive.stop();
      return;
    }
    timer.start();

    double scheduledTrajectoryTimeSeconds = Math.clamp(
        timer.get() / trajectoryTimeScale,
        0.0,
        trajectory.getTotalTime());

    if (totalDistanceMeters() <= MIN_DISTANCE_PATH_METERS) {
      projection = new ProjectionResult(0.0, 0, 0.0);
      pathProgressMeters = 0.0;
      closestSegmentIndex = 0;
      crossTrackErrorMeters = currentPose.getTranslation().getDistance(getPoseAtDistance(0.0, doFlip).getTranslation());
      nextWaypointIndex = getNextWaypointIndex(pathProgressMeters);
      targetTimeSeconds = scheduledTrajectoryTimeSeconds;
      targetProgressMeters = 0.0;
      scheduledProgressMeters = 0.0;
      lookaheadLimitProgressMeters = 0.0;
      minimumTargetProgressMeters = 0.0;
    } else {
      projection = projectPoseToPath(currentPose, doFlip, false);

      // Progress comes from the robot's current pose projected onto the path
      // polyline.
      // This avoids deadlocking at corners when odometry movement is not aligned with
      // the previous segment tangent.
      double maxProgressAdvanceMeters = Constants.Physical.TOP_SPEED * dtSeconds
          + PROGRESS_ADVANCE_MARGIN_METERS;
      double boundedProjectionProgressMeters = Math.min(
          projection.progressMeters,
          pathProgressMeters + maxProgressAdvanceMeters);
      pathProgressMeters = Math.max(pathProgressMeters, boundedProjectionProgressMeters);
      pathProgressMeters = Math.clamp(pathProgressMeters, 0.0, totalDistanceMeters());
      closestSegmentIndex = projection.segmentIndex;
      crossTrackErrorMeters = projection.crossTrackErrorMeters;
      nextWaypointIndex = getNextWaypointIndex(pathProgressMeters);

      scheduledProgressMeters = getDistanceAtTime(scheduledTrajectoryTimeSeconds);
      lookaheadLimitProgressMeters = getTargetProgressMeters(pathProgressMeters);
      minimumTargetProgressMeters = Math.max(
          0.0,
          pathProgressMeters - MAX_TARGET_BACKTRACK_METERS);
      targetProgressMeters = Math.clamp(
          scheduledProgressMeters,
          minimumTargetProgressMeters,
          lookaheadLimitProgressMeters);
      if (totalDistanceMeters() - pathProgressMeters <= FINAL_TARGET_CAPTURE_DISTANCE_METERS) {
        targetProgressMeters = totalDistanceMeters();
      }
      /*
       * boolean nearPathEnd =
       * totalDistanceMeters() - pathProgressMeters
       * <= FINAL_TARGET_CAPTURE_DISTANCE_METERS;
       * 
       * boolean trajectoryTimeNearEnd =
       * scheduledTrajectoryTimeSeconds
       * >= trajectory.getTotalTime() - 0.02;
       * 
       * if (nearPathEnd && trajectoryTimeNearEnd) {
       * targetProgressMeters = totalDistanceMeters();
       * }
       */
      targetTimeSeconds = getTimeAtDistance(targetProgressMeters);
    }

    runPassedEvents();
    if (drive.isAutonomousPathPaused()) {
      timer.stop();
      drive.stop();
      return;
    }
    double endTranslationSpeedLimitMetersPerSecond = getEndTranslationSpeedLimitMetersPerSecond(
        currentPose,
        doFlip);

    Optional<SwerveSample> targetSample = trajectory.sampleAt(targetTimeSeconds, doFlip)
        .map(this::applyLeftRightMirror);
    double finalTargetProgressMeters = targetProgressMeters;
    targetSample = targetSample.map(sample -> stopFinalTargetSample(sample, finalTargetProgressMeters));
    boolean reachedEnd = totalDistanceMeters() <= MIN_DISTANCE_PATH_METERS
        ? scheduledTrajectoryTimeSeconds >= trajectory.getTotalTime()
        : totalDistanceMeters() - pathProgressMeters <= FINAL_TARGET_CAPTURE_DISTANCE_METERS;
    boolean atFinishNow = reachedEnd && isAtFinishPose(doFlip);
    if (atFinishNow) {
      drive.stop();
    } else {
      targetSample.ifPresent(sample -> drive.followTrajectory(
          sample,
          1.0 / trajectoryTimeScale,
          endTranslationSpeedLimitMetersPerSecond));
    }
    targetSample.ifPresent(this::logTargetSample);

    Logger.recordOutput("Auto/PositionFollower/CurrentPose", currentPose);
    Logger.recordOutput("Auto/PositionFollower/PathProgressMeters", pathProgressMeters);
    Logger.recordOutput("Auto/PositionFollower/TargetProgressMeters", targetProgressMeters);
    Logger.recordOutput("Auto/PositionFollower/EndTranslationSpeedLimitMetersPerSecond",
        endTranslationSpeedLimitMetersPerSecond);
    Logger.recordOutput("Auto/PositionFollower/CrossTrackErrorMeters", crossTrackErrorMeters);
    Logger.recordOutput("Auto/PositionFollower/WantedChassisVelocities", drive.getWantedChassisVelocities());

    updateFinishSettleTimer(atFinishNow);
  }

  @Override
  public boolean isFinished() {
    if (trajectory.samples().isEmpty()) {
      return true;
    }
    return atFinishPose;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    timer.stop();
    finishSettleTimer.stop();
    drive.setAutonomousPathPaused(false);
  }

  private void logTargetSample(SwerveSample sample) {
    Logger.recordOutput("Auto/PositionFollower/TargetPose", sample.getPose());
    Logger.recordOutput("Auto/PositionFollower/TargetVelocity", new ChassisVelocities(sample.vx, sample.vy, sample.omega));
  }

  private void updateFinishSettleTimer(boolean atFinish) {
    if (atFinish) {
      if (!finishSettleTimer.isRunning()) {
        finishSettleTimer.restart();
      }
    } else {
      finishSettleTimer.stop();
      finishSettleTimer.reset();
    }

    atFinishPose = atFinish && finishSettleTimer.hasElapsed(FINISH_SETTLE_SECONDS);
    if (atFinishPose) {
      runPassedEvents(totalDistanceMeters());
    }

    Logger.recordOutput("Auto/PositionFollower/AtFinishPose", atFinish);
    Logger.recordOutput("Auto/PositionFollower/Finished", atFinishPose);
  }

  private boolean isAtFinishPose(boolean doFlip) {
    Optional<SwerveSample> finalSample = trajectory.getFinalSample(doFlip)
        .map(this::applyLeftRightMirror);
    if (finalSample.isEmpty()) {
      return true;
    }

    Pose2d currentPose = drive.getPose();
    Pose2d finalPose = finalSample.get().getPose();
    double translationErrorMeters = currentPose.getTranslation().getDistance(finalPose.getTranslation());
    double headingErrorRadians = Math.abs(MathUtil.angleModulus(
        finalPose.getRotation().getRadians() - currentPose.getRotation().getRadians()));
    ChassisVelocities measuredSpeeds = drive.getChassisVelocities();
    double translationSpeedMetersPerSecond = Math.hypot(
        measuredSpeeds.vx,
        measuredSpeeds.vy);

    Logger.recordOutput("Auto/PositionFollower/FinalTranslationErrorMeters", translationErrorMeters);
    Logger.recordOutput("Auto/PositionFollower/FinalHeadingErrorRadians", headingErrorRadians);
    Logger.recordOutput("Auto/PositionFollower/FinalTranslationSpeedMetersPerSecond",
        translationSpeedMetersPerSecond);
    return translationErrorMeters <= FINISH_TRANSLATION_TOLERANCE_METERS
        && translationSpeedMetersPerSecond <= FINISH_TRANSLATION_SPEED_TOLERANCE_METERS_PER_SECOND
        && headingErrorRadians <= FINISH_HEADING_TOLERANCE_RADIANS;
  }

  private double getTargetProgressMeters(double progressMeters) {
    double remainingMeters = totalDistanceMeters() - progressMeters;
    if (remainingMeters <= FINAL_TARGET_CAPTURE_DISTANCE_METERS) {
      return totalDistanceMeters();
    }

    double endTaperScale = Math.clamp(
        remainingMeters / END_LOOKAHEAD_TAPER_DISTANCE_METERS,
        0.0,
        1.0);
    double lookaheadMeters = Math.min(
        remainingMeters,
        LOOKAHEAD_METERS * endTaperScale);
    double targetProgressMeters = Math.clamp(progressMeters + lookaheadMeters, 0.0, totalDistanceMeters());
    if (!ENABLE_WAYPOINT_GATES || nextWaypointIndex >= waypointProgressMeters.size()) {
      return targetProgressMeters;
    }
    return Math.min(targetProgressMeters, waypointProgressMeters.get(nextWaypointIndex));
  }

  private double getEndTranslationSpeedLimitMetersPerSecond(Pose2d currentPose, boolean doFlip) {
    double remainingPathMeters = Math.max(0.0, totalDistanceMeters() - pathProgressMeters);
    double finalPoseDistanceMeters = trajectory.getFinalSample(doFlip)
        .map(this::applyLeftRightMirror)
        .map(sample -> currentPose.getTranslation().getDistance(sample.getPose().getTranslation()))
        .orElse(remainingPathMeters);
    double usableBrakingDistanceMeters = Math.max(
        0.0,
        Math.max(remainingPathMeters, finalPoseDistanceMeters));
    double brakingAcceleration = Constants.Physical.Drive.AUTO_MAX_TRANSLATION_ACCELERATION_METERS_PER_SECOND_SQUARED
        * STOP_BRAKING_ACCELERATION_UTILIZATION;
    double responseVelocity = brakingAcceleration * BRAKING_RESPONSE_TIME_SECONDS;
    double stoppingSpeedMetersPerSecond = STOP_APPROACH_SPEED_SCALE
        * (-responseVelocity + Math.sqrt(
            responseVelocity * responseVelocity
                + 2.0 * brakingAcceleration * usableBrakingDistanceMeters));
    return Math.clamp(
        stoppingSpeedMetersPerSecond,
        0.0,
        Constants.Physical.Drive.AUTO_MAX_TRANSLATION_SPEED_METERS_PER_SECOND);
  }

  private double calculateTrajectoryTimeScale() {
    double timeScale = 1.0;
    for (SwerveSample sample : trajectory.samples()) {
      double translationSpeed = Math.hypot(sample.vx, sample.vy);
      double translationAcceleration = Math.hypot(sample.ax, sample.ay);
      timeScale = Math.max(
          timeScale,
          translationSpeed / Constants.Physical.Drive.AUTO_MAX_TRANSLATION_SPEED_METERS_PER_SECOND);
      timeScale = Math.max(
          timeScale,
          Math.sqrt(translationAcceleration
              / (Constants.Physical.Drive.AUTO_MAX_TRANSLATION_ACCELERATION_METERS_PER_SECOND_SQUARED
                  * TRAJECTORY_TRANSLATION_ACCELERATION_UTILIZATION)));
      timeScale = Math.max(
          timeScale,
          Math.abs(sample.omega) / Constants.Physical.Drive.AUTO_MAX_ANGULAR_SPEED_RADIANS_PER_SECOND);
      timeScale = Math.max(
          timeScale,
          Math.sqrt(Math.abs(sample.alpha)
              / Constants.Physical.Drive.AUTO_MAX_ANGULAR_ACCELERATION_RADIANS_PER_SECOND_SQUARED));
    }
    return timeScale;
  }

  private ProjectionResult projectPoseToPath(Pose2d pose, boolean doFlip, boolean globalSearch) {
    if (pathPoints.size() < 2) {
      return new ProjectionResult(0.0, 0, 0.0);
    }

    Translation2d translation = pose.getTranslation();
    double searchStartMeters = globalSearch
        ? 0.0
        : Math.max(0.0, pathProgressMeters - PROJECTION_SEARCH_BACKTRACK_METERS);
    double searchEndMeters = globalSearch
        ? totalDistanceMeters()
        : Math.min(totalDistanceMeters(), pathProgressMeters + PROJECTION_SEARCH_FORWARD_METERS);

    double bestDistanceSquared = Double.POSITIVE_INFINITY;
    double bestProgressMeters = pathProgressMeters;
    int bestSegmentIndex = closestSegmentIndex;

    for (int i = 0; i < pathPoints.size() - 1; i++) {
      PathPoint startPoint = pathPoints.get(i);
      PathPoint endPoint = pathPoints.get(i + 1);
      if (endPoint.distance < searchStartMeters || startPoint.distance > searchEndMeters) {
        continue;
      }

      Translation2d start = getPathPointTranslation(startPoint, doFlip);
      Translation2d end = getPathPointTranslation(endPoint, doFlip);
      Translation2d segment = end.minus(start);
      double segmentLengthSquared = segment.getX() * segment.getX() + segment.getY() * segment.getY();
      double interpolation = 0.0;

      if (segmentLengthSquared > 1e-9) {
        double projectedLength = (translation.getX() - start.getX()) * segment.getX()
            + (translation.getY() - start.getY()) * segment.getY();
        interpolation = Math.clamp(projectedLength / segmentLengthSquared, 0.0, 1.0);
      }

      Translation2d projected = start.plus(segment.times(interpolation));
      double distanceSquared = translation.getDistance(projected);
      distanceSquared *= distanceSquared;

      if (distanceSquared < bestDistanceSquared) {
        bestDistanceSquared = distanceSquared;
        bestProgressMeters = MathUtil.lerp(startPoint.distance, endPoint.distance, interpolation);
        bestSegmentIndex = i;
      }
    }

    if (bestDistanceSquared == Double.POSITIVE_INFINITY) {
      return projectPoseToPath(pose, doFlip, true);
    }

    return new ProjectionResult(
        Math.clamp(bestProgressMeters, 0.0, totalDistanceMeters()),
        bestSegmentIndex,
        Math.sqrt(bestDistanceSquared));
  }

  private Translation2d getPathPointTranslation(PathPoint point, boolean doFlip) {
    SwerveSample sample = applyLeftRightMirror(doFlip ? point.sample.flipped() : point.sample);
    return sample.getPose().getTranslation();
  }

  private double getDistanceToNextWaypoint(Pose2d currentPose, boolean doFlip) {
    if (nextWaypointIndex >= waypointProgressMeters.size()) {
      return 0.0;
    }
    Pose2d waypointPose = getPoseAtDistance(waypointProgressMeters.get(nextWaypointIndex), doFlip);
    return currentPose.getTranslation().getDistance(waypointPose.getTranslation());
  }

  private int getNextWaypointIndex(double progressMeters) {
    for (int i = 0; i < waypointProgressMeters.size(); i++) {
      if (waypointProgressMeters.get(i) > progressMeters + WAYPOINT_RELEASE_TOLERANCE_METERS) {
        return i;
      }
    }
    return waypointProgressMeters.size();
  }

  private Pose2d getPoseAtDistance(double distanceMeters, boolean doFlip) {
    Optional<SwerveSample> sample = trajectory.sampleAt(getTimeAtDistance(distanceMeters), doFlip)
        .map(this::applyLeftRightMirror);
    return sample.map(SwerveSample::getPose).orElseGet(Pose2d::new);
  }

  private SwerveSample applyLeftRightMirror(SwerveSample sample) {
    return mirrorLeftRight ? sample.mirrorY() : sample;
  }

  private SwerveSample stopFinalTargetSample(SwerveSample sample, double targetProgressMeters) {
    if (targetProgressMeters < totalDistanceMeters() - MIN_DISTANCE_PATH_METERS
        || (totalDistanceMeters() <= MIN_DISTANCE_PATH_METERS && sample.t < trajectory.getTotalTime())) {
      return sample;
    }

    return new SwerveSample(
        sample.t,
        sample.x,
        sample.y,
        sample.heading,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0);
  }

  private double getTimeAtDistance(double distanceMeters) {
    if (pathPoints.isEmpty()) {
      return 0.0;
    }
    if (distanceMeters <= 0.0) {
      return pathPoints.get(0).timeSeconds;
    }
    if (distanceMeters >= totalDistanceMeters()) {
      return pathPoints.get(pathPoints.size() - 1).timeSeconds;
    }

    for (int i = 0; i < pathPoints.size() - 1; i++) {
      PathPoint start = pathPoints.get(i);
      PathPoint end = pathPoints.get(i + 1);
      if (distanceMeters <= end.distance) {
        double segmentDistance = end.distance - start.distance;
        if (segmentDistance <= 1e-9) {
          return end.timeSeconds;
        }
        double interpolation = (distanceMeters - start.distance) / segmentDistance;
        return MathUtil.lerp(start.timeSeconds, end.timeSeconds, interpolation);
      }
    }

    return pathPoints.get(pathPoints.size() - 1).timeSeconds;
  }

  private double getDistanceAtTime(double timeSeconds) {
    if (pathPoints.isEmpty() || timeSeconds <= pathPoints.get(0).timeSeconds) {
      return 0.0;
    }
    if (timeSeconds >= pathPoints.get(pathPoints.size() - 1).timeSeconds) {
      return totalDistanceMeters();
    }

    for (int i = 0; i < pathPoints.size() - 1; i++) {
      PathPoint start = pathPoints.get(i);
      PathPoint end = pathPoints.get(i + 1);
      if (timeSeconds <= end.timeSeconds) {
        double segmentTime = end.timeSeconds - start.timeSeconds;
        if (segmentTime <= 1e-9) {
          return end.distance;
        }
        double interpolation = (timeSeconds - start.timeSeconds) / segmentTime;
        return MathUtil.lerp(start.distance, end.distance, interpolation);
      }
    }

    return totalDistanceMeters();
  }

  private double totalDistanceMeters() {
    return pathPoints.isEmpty() ? 0.0 : pathPoints.get(pathPoints.size() - 1).distance;
  }

  private List<PathPoint> buildPathPoints() {
    List<PathPoint> points = new ArrayList<>();
    List<SwerveSample> samples = trajectory.samples();
    if (samples.isEmpty()) {
      return points;
    }

    double firstTimeSeconds = samples.get(0).t;
    double finalTimeSeconds = trajectory.getTotalTime();
    double timeSeconds = firstTimeSeconds;
    double distanceMeters = 0.0;
    SwerveSample previousSample = samples.get(0);
    points.add(new PathPoint(firstTimeSeconds, distanceMeters, previousSample));

    while (timeSeconds < finalTimeSeconds - 1e-9) {
      timeSeconds = Math.min(timeSeconds + ARC_SAMPLE_PERIOD_SECONDS, finalTimeSeconds);
      Optional<SwerveSample> optionalSample = trajectory.sampleAt(timeSeconds, false);
      if (optionalSample.isEmpty()) {
        continue;
      }

      SwerveSample sample = optionalSample.get();
      distanceMeters += previousSample.getPose().getTranslation().getDistance(sample.getPose().getTranslation());
      points.add(new PathPoint(timeSeconds, distanceMeters, sample));
      previousSample = sample;
    }

    return points;
  }

  private void runPassedEvents() {
    double triggerValue = totalDistanceMeters() <= MIN_DISTANCE_PATH_METERS ? timer.get() : pathProgressMeters;
    runPassedEvents(triggerValue);
  }

  private void runPassedEvents(double triggerValue) {
    while (nextEventIndex < pathEvents.size()
        && triggerValue >= pathEvents.get(nextEventIndex).triggerValue) {
      PathEvent pathEvent = pathEvents.get(nextEventIndex);
      Command eventCommand = pathEvent.commandSupplier.get();
      boolean pauseStarted = false;
      if (eventCommand != null) {
        if (pathEvent.pausePath && pathEvent.durationSeconds > 0.0) {
          drive.setAutonomousPathPaused(true);
          drive.stop();
          pauseStarted = true;
        }
        CommandScheduler.getInstance().schedule(
            pathEvent.durationSeconds > 0.0
                ? new TimedEventCommand(
                    drive,
                    eventCommand,
                    pathEvent.durationSeconds,
                    pathEvent.pausePath)
                : eventCommand);
      }
      nextEventIndex++;
      if (pauseStarted) {
        break;
      }
    }
  }

  private boolean shouldFlipForAlliance() {
    if (!Constants.Field.ENABLE_ALLIANCE_FLIP || Constants.Field.FIELD_LENGTH_METERS <= 0
        || Constants.Field.FIELD_WIDTH_METERS <= 0) return false;
    Optional<Alliance> alliance = MatchState.getAlliance();
    if (alliance.isEmpty()) {
      if (!warnedAllianceUnknown) {
        DriverStationErrors.reportWarning(
            "Alliance is unknown while running " + trajectoryName + "; using blue Choreo poses.",
            false);
        warnedAllianceUnknown = true;
      }
      return false;
    }
    return Constants.Field.ENABLE_ALLIANCE_FLIP && Constants.Field.FIELD_LENGTH_METERS > 0
        && Constants.Field.FIELD_WIDTH_METERS > 0 && alliance.get() == Alliance.RED;
  }

  private List<Double> loadWaypointProgressMeters() {
    List<Double> waypoints = new ArrayList<>();
    File trajectoryFile = getChoreoTrajectoryFile();

    try (FileReader reader = new FileReader(trajectoryFile)) {
      JsonObject root = JsonParser.parseReader(reader).getAsJsonObject();
      if (root.has("trajectory") && root.get("trajectory").isJsonObject()) {
        JsonObject trajectoryObject = root.getAsJsonObject("trajectory");
        if (trajectoryObject.has("waypoints") && trajectoryObject.get("waypoints").isJsonArray()) {
          for (JsonElement waypointElement : trajectoryObject.getAsJsonArray("waypoints")) {
            double waypointTimeSeconds = waypointElement.getAsDouble();
            double waypointProgressMeters = getDistanceAtTime(waypointTimeSeconds);
            if (waypoints.isEmpty()
                || Math.abs(waypointProgressMeters - waypoints.get(waypoints.size() - 1)) > MIN_DISTANCE_PATH_METERS) {
              waypoints.add(waypointProgressMeters);
            }
          }
        }
      }
    } catch (IOException | RuntimeException ex) {
      waypoints.clear();
    }

    double totalDistanceMeters = totalDistanceMeters();
    if (waypoints.isEmpty()
        || Math.abs(waypoints.get(waypoints.size() - 1) - totalDistanceMeters) > MIN_DISTANCE_PATH_METERS) {
      waypoints.add(totalDistanceMeters);
    }

    waypoints.sort(Double::compareTo);
    return waypoints;
  }

  private List<PathEvent> loadPathEvents() {
    List<PathEvent> events = loadJsonPathEvents();
    if (!events.isEmpty()) {
      return events;
    }



    events.sort(Comparator.comparingDouble(event -> event.triggerValue));
    return events;
  }

  private List<PathEvent> loadJsonPathEvents() {
    List<PathEvent> events = new ArrayList<>();
    File trajectoryFile = getChoreoTrajectoryFile();

    try (FileReader reader = new FileReader(trajectoryFile)) {
      JsonObject root = JsonParser.parseReader(reader).getAsJsonObject();
      if (!root.has("events") || !root.get("events").isJsonArray()) {
        return events;
      }

      for (JsonElement eventElement : root.getAsJsonArray("events")) {
        if (!eventElement.isJsonObject()) {
          continue;
        }

        Optional<Supplier<Command>> commandSupplier = Optional.empty();
        double timestampSeconds;
        double durationSeconds;
        boolean pausePath;
        try {
          JsonObject eventObject = eventElement.getAsJsonObject();
          Optional<Double> eventTimestampSeconds = getEventTimestamp(eventObject);
          if (eventTimestampSeconds.isEmpty()) {
            continue;
          }

          timestampSeconds = eventTimestampSeconds.get();
          double offsetSeconds = getEventOffsetSeconds(eventObject);
          durationSeconds = Math.abs(offsetSeconds);
          pausePath = offsetSeconds < 0.0;
          String markerName = getString(eventObject, "name");
          JsonElement commandElement = eventObject.get("event");
          if (commandElement != null && commandElement.isJsonObject()) {
            commandSupplier = parseChoreoEventCommand(commandElement.getAsJsonObject(), markerName);
          } else if (namedCommands.containsKey(markerName)) {
            commandSupplier = Optional.of(namedCommandSupplier(markerName));
          }
        } catch (ClassCastException | IllegalStateException | NullPointerException ex) {
          continue;
        }

        commandSupplier.ifPresent(
            supplier -> events.add(
                new PathEvent(
                    getEventTriggerValue(timestampSeconds),
                    durationSeconds,
                    pausePath,
                    supplier)));
      }
    } catch (IOException | RuntimeException ex) {
      return events;
    }

    events.sort(Comparator.comparingDouble(event -> event.triggerValue));
    return events;
  }

  private File getChoreoTrajectoryFile() {
    return new File(
        new File(Filesystem.getDeployDirectory(), "choreo"),
        trajectoryName.endsWith(".traj") ? trajectoryName : trajectoryName + ".traj");
  }

  private Optional<Double> getEventTimestamp(JsonObject eventObject) {
    JsonObject from = getObject(eventObject, "from");
    if (from == null || !hasNumber(from, "targetTimestamp")) {
      return Optional.empty();
    }
    return Optional.of(from.get("targetTimestamp").getAsDouble());
  }

  private double getEventOffsetSeconds(JsonObject eventObject) {
    JsonObject offset = getObject(getObject(eventObject, "from"), "offset");
    if (!hasNumber(offset, "val")) {
      return 0.0;
    }

    double offsetSeconds = offset.get("val").getAsDouble();
    return Double.isFinite(offsetSeconds) ? offsetSeconds : 0.0;
  }

  private double getEventTriggerValue(double timestampSeconds) {
    return totalDistanceMeters() <= MIN_DISTANCE_PATH_METERS
        ? timestampSeconds
        : getDistanceAtTime(timestampSeconds);
  }

  private Optional<Supplier<Command>> parseChoreoEventCommand(JsonObject commandObject, String markerName) {
    String type = getString(commandObject, "type");
    JsonObject data = getObject(commandObject, "data");
    if (data == null) {
      data = new JsonObject();
    }

    if (type.equals("named")) {
      String commandName = getString(data, "name");
      if (commandName.isEmpty()) {
        return Optional.empty();
      }
      return Optional.of(namedCommandSupplier(commandName));
    }

    if (type.equals("wait")) {
      JsonObject waitTime = getObject(data, "waitTime");
      if (waitTime == null || !hasNumber(waitTime, "val")) {
        return Optional.empty();
      }
      double waitSeconds = waitTime.get("val").getAsDouble();
      return Optional.of(() -> Commands.waitSeconds(waitSeconds));
    }

    if ((type.equals("parallel") || type.equals("sequential") || type.equals("race"))
        && data.has("commands")
        && data.get("commands").isJsonArray()) {
      List<Supplier<Command>> suppliers = new ArrayList<>();
      for (JsonElement childElement : data.getAsJsonArray("commands")) {
        if (childElement.isJsonObject()) {
          parseChoreoEventCommand(childElement.getAsJsonObject(), markerName).ifPresent(suppliers::add);
        }
      }

      if (suppliers.isEmpty()) {
        return Optional.empty();
      }

      return Optional.of(() -> buildCommandGroup(type, suppliers));
    }

    if (namedCommands.containsKey(markerName)) {
      return Optional.of(namedCommandSupplier(markerName));
    }

    DriverStationErrors.reportWarning(
        "Unsupported Choreo event type '" + type + "' in " + trajectoryName + ".", false);
    return Optional.empty();
  }

  private JsonObject getObject(JsonObject object, String key) {
    if (object == null || !object.has(key) || !object.get(key).isJsonObject()) {
      return null;
    }
    return object.getAsJsonObject(key);
  }

  private String getString(JsonObject object, String key) {
    if (object == null || !object.has(key) || !object.get(key).isJsonPrimitive()) {
      return "";
    }
    return object.get(key).getAsString();
  }

  private boolean hasNumber(JsonObject object, String key) {
    return object != null
        && object.has(key)
        && object.get(key).isJsonPrimitive()
        && object.get(key).getAsJsonPrimitive().isNumber();
  }

  private Supplier<Command> namedCommandSupplier(String commandName) {
    return () -> {
      Supplier<Command> supplier = namedCommands.get(commandName);
      if (supplier == null) {
        return Commands.runOnce(
            () -> DriverStationErrors.reportWarning(
                "No command bound for Choreo event '" + commandName + "'.", false));
      }
      return supplier.get();
    };
  }

  private Command buildCommandGroup(String type, List<Supplier<Command>> suppliers) {
    Command[] commands = suppliers.stream().map(Supplier::get).toArray(Command[]::new);
    if (type.equals("sequential")) {
      return Commands.sequence(commands);
    }
    if (type.equals("race")) {
      return Commands.race(commands);
    }
    return Commands.parallel(commands);
  }

  private static class PathPoint {
    private final double timeSeconds;
    private final double distance;
    private final SwerveSample sample;

    private PathPoint(double timeSeconds, double distanceMeters, SwerveSample sample) {
      this.timeSeconds = timeSeconds;
      this.distance = distanceMeters;
      this.sample = sample;
    }
  }

  private static class ProjectionResult {
    private final double progressMeters;
    private final int segmentIndex;
    private final double crossTrackErrorMeters;

    private ProjectionResult(double progressMeters, int segmentIndex, double crossTrackErrorMeters) {
      this.progressMeters = progressMeters;
      this.segmentIndex = segmentIndex;
      this.crossTrackErrorMeters = crossTrackErrorMeters;
    }
  }

  private static class PathEvent {
    private final double triggerValue;
    private final double durationSeconds;
    private final boolean pausePath;
    private final Supplier<Command> commandSupplier;

    private PathEvent(
        double triggerValue,
        double durationSeconds,
        boolean pausePath,
        Supplier<Command> commandSupplier) {
      this.triggerValue = triggerValue;
      this.durationSeconds = durationSeconds;
      this.pausePath = pausePath;
      this.commandSupplier = commandSupplier;
    }
  }

  private static class TimedEventCommand extends Command {
    private final Drive drive;
    private final Command eventCommand;
    private final double durationSeconds;
    private final boolean pausePath;
    private final Timer timer = new Timer();

    private TimedEventCommand(
        Drive drive,
        Command eventCommand,
        double durationSeconds,
        boolean pausePath) {
      this.drive = drive;
      this.eventCommand = eventCommand;
      this.durationSeconds = durationSeconds;
      this.pausePath = pausePath;
      addRequirements(eventCommand.getRequirements().toArray(Subsystem[]::new));
    }

    @Override
    public void initialize() {
      eventCommand.initialize();
      if (pausePath) {
        drive.setAutonomousPathPaused(true);
        drive.stop();
      }
      timer.restart();
    }

    @Override
    public void execute() {
      if (pausePath) {
        // Keep the position follower paused for the full negative marker offset,
        // even if the wrapped command changes the drive pause state itself.
        drive.setAutonomousPathPaused(true);
        drive.stop();
      }
      eventCommand.execute();
    }

    @Override
    public void end(boolean interrupted) {
      timer.stop();
      // Reaching the marker duration interrupts the wrapped command so it can
      // undo any state that should not persist past the offset.
      eventCommand.end(true);
      if (pausePath) {
        drive.setAutonomousPathPaused(false);
      }
    }

    @Override
    public boolean isFinished() {
      return timer.hasElapsed(durationSeconds);
    }
  }
}
