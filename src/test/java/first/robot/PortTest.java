package first.robot;

import first.robot.auto.ChoreoTrajectory;
import first.robot.subsystems.Drive.DriveConstants;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import static org.junit.jupiter.api.Assertions.*;

class PortTest {
    @TempDir Path directory;

    @Test void rectangular2025GeometryAndMk5R2() {
        double x = 13.375 * 0.0254;
        double y = 10.375 * 0.0254;
        var modules = DriveConstants.moduleTranslations;
        assertEquals(4, modules.length);
        assertEquals(x, modules[0].getX(), 1e-9);
        assertEquals(y, modules[0].getY(), 1e-9);
        assertEquals(x, modules[1].getX(), 1e-9);
        assertEquals(-y, modules[1].getY(), 1e-9);
        assertEquals(-x, modules[2].getX(), 1e-9);
        assertEquals(y, modules[2].getY(), 1e-9);
        assertEquals(-x, modules[3].getX(), 1e-9);
        assertEquals(-y, modules[3].getY(), 1e-9);
        assertEquals(6.03, Constants.Ratios.Drive.DRIVE_GEAR_RATIO);
        assertEquals(26.09, Constants.Ratios.Drive.STEER_GEAR_RATIO);
    }

    @Test void discoversOnlyTrajectoryFilesInSortedOrder() throws Exception {
        Files.writeString(directory.resolve("Z.traj"), "{}");
        Files.writeString(directory.resolve("A.traj"), "{}");
        Files.writeString(directory.resolve("README.txt"), "hello");
        Files.createDirectory(directory.resolve("folder.traj"));
        assertEquals(List.of("A", "Z"), ChoreoTrajectory.availableNames(directory));
        assertTrue(ChoreoTrajectory.availableNames(directory.resolve("missing")).isEmpty());
    }

    @Test void readsAndInterpolatesDeployedSwerveSamples() throws Exception {
        Path file = directory.resolve("Test.traj");
        Files.writeString(file, trajectory(1));
        var path = ChoreoTrajectory.read(file);
        assertEquals(2, path.samples().size());
        assertEquals(1.0, path.getTotalTime(), 1e-9);
        var middle = path.sampleAt(0.5, false).orElseThrow();
        assertEquals(0.5, middle.x, 1e-9);
        assertEquals(1.0, middle.vx, 1e-9);
        assertEquals(Math.PI, Math.abs(middle.getPose().getRotation().getRadians()), 1e-8);
        assertEquals(0.0, path.sampleAt(-1, false).orElseThrow().x, 1e-9);
        assertEquals(1.0, path.sampleAt(2, false).orElseThrow().x, 1e-9);
    }

    @Test void rejectsRepeatedSampleTimestamps() throws Exception {
        Path file = directory.resolve("Invalid.traj");
        Files.writeString(file, trajectory(0));
        assertThrows(IllegalArgumentException.class, () -> ChoreoTrajectory.read(file));
    }

    private static String trajectory(double endTime) {
        return """
            {"version":3,"trajectory":{"sampleType":"Swerve","samples":[
              {"t":0,"x":0,"y":0,"heading":3.12413936106985,"vx":1,"vy":0,"omega":0,"ax":0,"ay":0,"alpha":0},
              {"t":%s,"x":1,"y":0,"heading":-3.12413936106985,"vx":1,"vy":0,"omega":0,"ax":0,"ay":0,"alpha":0}
            ]}}
            """.formatted(endTime);
    }
}
