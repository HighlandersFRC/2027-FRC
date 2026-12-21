package first.robot.tools.logging;

import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

public class TunableNumber {
    private final TunableDouble entry;
    private double previousValue;

    public TunableNumber(String name, double defaultValue) {
        previousValue = defaultValue;
        entry = Tunables.addDouble(name, defaultValue);
    }
    public double get() {
        previousValue = entry.get();
        return previousValue;
    }
    public void set(double value) { entry.set(value); }
    public boolean changed() { return entry.get() != previousValue; }
}
