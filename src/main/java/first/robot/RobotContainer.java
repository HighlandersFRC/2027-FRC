package first.robot;

import first.robot.auto.ChoreoTrajectory;
import first.robot.commands.Autos;
import first.robot.commands.ZeroYaw;
import first.robot.subsystems.Drive.Drive;
import first.robot.subsystems.Superstructure;
import first.robot.subsystems.Superstructure.SuperstructureState;
import java.util.LinkedHashMap;
import java.util.Map;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.RobotState;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

public class RobotContainer {
    public final Drive drive = new Drive();
    public final Superstructure superstructure = new Superstructure(drive);
    private final Selectable<String> autoChooser = new Selectable<>();
    private final Selectable<Boolean> autoSideChooser = new Selectable<>();
    private final Autos autos = new Autos(drive, () -> Boolean.TRUE.equals(autoSideChooser.getSelected()));
    private final Map<String, Command> autoCommands = new LinkedHashMap<>();

    public RobotContainer() {
        autoChooser.addDefault("Nothing", "");
        bindAutoEvents();
        for (String name : ChoreoTrajectory.availableNames()) {
            ChoreoTrajectory.load(name).ifPresent(trajectory -> {
                autoCommands.put(name, autos.trajectoryAuto(name, trajectory));
                autoChooser.add(name, name);
            });
        }
        autoSideChooser.addDefault("As Authored", false);
        if (Constants.Field.FIELD_WIDTH_METERS > 0) {
            autoSideChooser.add("Mirror Left/Right", true);
        }
        Tunables.publish("Auto Chooser", autoChooser);
        Tunables.publish("Auto Side", autoSideChooser);
        OI.driverViewButton.and(RobotState::isTeleopEnabled).onTrue(new ZeroYaw(drive));
        drive.setDefaultCommand(Commands.run(() -> {
            if (RobotState.isTeleopEnabled()) drive.teleopFieldCentric();
            else drive.stop();
        }, drive));
    }

    private void bindAutoEvents() {
    }

    public Command getAutonomousCommand() {
        return autoCommands.getOrDefault(autoChooser.getSelected(), Commands.none());
    }
    public void disabledInit() { resetDrive(SuperstructureState.IDLE); }
    public void autonomousInit() { resetDrive(SuperstructureState.DEFAULT); }
    public void teleopInit() { resetDrive(SuperstructureState.DEFAULT); }
    private void resetDrive(SuperstructureState state) {
        drive.stop();
        drive.setAutonomousPathPaused(false);
        superstructure.setWantedState(state);
    }
}
