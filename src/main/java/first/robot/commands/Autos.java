package first.robot.commands;

import first.robot.auto.ChoreoTrajectory;
import first.robot.subsystems.Drive.Drive;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

public class Autos {
    private final Drive drive;
    private final BooleanSupplier mirrorLeftRightSupplier;
    private final Map<String, Supplier<Command>> namedCommands = new HashMap<>();

    public Autos(Drive drive, BooleanSupplier mirrorLeftRightSupplier) {
        this.drive = drive;
        this.mirrorLeftRightSupplier = mirrorLeftRightSupplier;
        bindNamedCommand("Wait", Commands::none);
    }
    public void bindNamedCommand(String name, Supplier<Command> supplier) { namedCommands.put(name, supplier); }
    public Command trajectoryAuto(String name, ChoreoTrajectory trajectory) {
        return new FollowChoreoByPosition(name, drive, namedCommands, mirrorLeftRightSupplier,
                java.util.Optional.of(trajectory));
    }
}
