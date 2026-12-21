package first.robot;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.XboxController;
import org.wpilib.command2.button.Trigger;

public final class OI {
    private OI() {}
    public static final XboxController driverController = new XboxController(0);
    public static final Trigger driverViewButton = new Trigger(
            () -> driverController.isConnected() && driverController.getViewButton());

    public static double getDriverLeftX() {
        if (!driverController.isConnected()) return 0;
        double x = -driverController.getLeftX(), y = driverController.getLeftY();
        return Math.hypot(x, y) < Constants.OperatorConstants.LEFT_STICK_DEADZONE ? 0 : x;
    }
    public static double getDriverLeftY() {
        if (!driverController.isConnected()) return 0;
        double x = -driverController.getLeftX(), y = driverController.getLeftY();
        return Math.hypot(x, y) < Constants.OperatorConstants.LEFT_STICK_DEADZONE ? 0 : y;
    }
    public static double getDriverRightX() {
        if (!driverController.isConnected()) return 0;
        double x = driverController.getRightX(), y = driverController.getRightY();
        return Math.hypot(x, y) < Constants.OperatorConstants.RIGHT_STICK_DEADZONE ? 0 : x;
    }
    public static boolean isRedSide() {
        return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }
}
