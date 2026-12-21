package first.robot.auto;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.stream.Stream;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Filesystem;

public final class ChoreoTrajectory {
    private final List<SwerveSample> samples;
    public ChoreoTrajectory(List<SwerveSample> samples) { this.samples = List.copyOf(samples); }
    public List<SwerveSample> samples() { return samples; }
    public double getTotalTime() { return samples.isEmpty() ? 0 : samples.getLast().t; }

    public static Path deployDirectory() { return Filesystem.getDeployDirectory().toPath().resolve("choreo"); }

    public static List<String> availableNames() { return availableNames(deployDirectory()); }
    public static List<String> availableNames(Path directory) {
        if (!Files.isDirectory(directory)) return List.of();
        try (Stream<Path> paths = Files.list(directory)) {
            return paths.filter(Files::isRegularFile)
                    .map(p -> p.getFileName().toString())
                    .filter(name -> name.endsWith(".traj") && name.length() > 5)
                    .map(name -> name.substring(0, name.length() - 5))
                    .sorted().toList();
        } catch (IOException ex) {
            DriverStationErrors.reportWarning("Could not list Choreo directory: " + ex.getMessage(), false);
            return List.of();
        }
    }

    public static Optional<ChoreoTrajectory> load(String name) {
        try {
            if (name.isBlank() || name.contains("/") || name.contains("\\")) return Optional.empty();
            return Optional.of(read(deployDirectory().resolve(name + ".traj")));
        } catch (IOException | RuntimeException ex) {
            DriverStationErrors.reportWarning("Unable to load Choreo path '" + name + "': " + ex.getMessage(), false);
            return Optional.empty();
        }
    }

    public static ChoreoTrajectory read(Path file) throws IOException {
        try (var reader = Files.newBufferedReader(file)) {
            JsonObject root = JsonParser.parseReader(reader).getAsJsonObject();
            JsonObject trajectory = root.getAsJsonObject("trajectory");
            if (!"Swerve".equals(trajectory.get("sampleType").getAsString())) {
                throw new IllegalArgumentException("Expected a Swerve trajectory");
            }
            List<SwerveSample> samples = new ArrayList<>();
            double previousTime = -1;
            for (var element : trajectory.getAsJsonArray("samples")) {
                JsonObject s = element.getAsJsonObject();
                double t = number(s, "t");
                if (t < 0 || t <= previousTime) throw new IllegalArgumentException("Invalid sample timestamps");
                samples.add(new SwerveSample(t, number(s, "x"), number(s, "y"), number(s, "heading"),
                        number(s, "vx"), number(s, "vy"), number(s, "omega"), number(s, "ax"),
                        number(s, "ay"), number(s, "alpha")));
                previousTime = t;
            }
            if (samples.isEmpty()) throw new IllegalArgumentException("Path contains no samples");
            return new ChoreoTrajectory(samples);
        }
    }

    private static double number(JsonObject object, String key) {
        double value = object.get(key).getAsDouble();
        if (!Double.isFinite(value)) throw new IllegalArgumentException("Non-finite sample field: " + key);
        return value;
    }

    public Optional<SwerveSample> getInitialSample(boolean flip) {
        return samples.isEmpty() ? Optional.empty() : Optional.of(transform(samples.getFirst(), flip));
    }
    public Optional<SwerveSample> getFinalSample(boolean flip) {
        return samples.isEmpty() ? Optional.empty() : Optional.of(transform(samples.getLast(), flip));
    }
    public Optional<SwerveSample> sampleAt(double time, boolean flip) {
        if (samples.isEmpty()) return Optional.empty();
        if (time <= samples.getFirst().t) return getInitialSample(flip);
        if (time >= getTotalTime()) return getFinalSample(flip);
        int low = 0, high = samples.size() - 1;
        while (high - low > 1) {
            int middle = (low + high) / 2;
            if (samples.get(middle).t <= time) low = middle; else high = middle;
        }
        SwerveSample start = samples.get(low), end = samples.get(high);
        return Optional.of(transform(start.interpolate(end, (time - start.t) / (end.t - start.t)), flip));
    }
    private static SwerveSample transform(SwerveSample sample, boolean flip) {
        return flip ? sample.flipped() : sample;
    }
}
