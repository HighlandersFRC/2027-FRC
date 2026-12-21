package first.robot.subsystems;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import first.robot.subsystems.Drive.Drive;
import first.robot.subsystems.Drive.Drive.DriveState;

public class Superstructure extends SubsystemBase {
    public enum SuperstructureState { IDLE, DEFAULT }
    private final Drive driveSubsystem;
    private SuperstructureState currentState = SuperstructureState.IDLE;
    private SuperstructureState wantedState = SuperstructureState.IDLE;

    public Superstructure(Drive drive) { driveSubsystem = drive; }
    public void setWantedState(SuperstructureState state) { wantedState = state; }
    public SuperstructureState getCurrentState() { return currentState; }
    public SuperstructureState getWantedState() { return wantedState; }

    private void applyState() {
        switch (currentState) {
            case IDLE -> driveSubsystem.setWantedState(DriveState.IDLE);
            case DEFAULT -> driveSubsystem.setWantedState(DriveState.DEFAULT);
        }
    }

    @Override
    public void periodic() {
        currentState = wantedState;
        applyState();
        Logger.recordOutput("States/Superstructure State", currentState);
    }
}
