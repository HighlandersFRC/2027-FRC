// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.wpilib.command2.CommandScheduler;

public class Robot extends LoggedRobot {
    private final RobotContainer container;

    public Robot() {
        Logger.recordMetadata("ProjectName", "2027-FRC");
        Logger.addDataReceiver(new NT4Publisher());
        Logger.start();
        container = new RobotContainer();
    }
    @Override public void robotPeriodic() { CommandScheduler.getInstance().run(); }
    @Override public void disabledInit() {
        CommandScheduler.getInstance().cancelAll();
        container.disabledInit();
    }
    @Override public void autonomousInit() {
        CommandScheduler.getInstance().cancelAll();
        container.autonomousInit();
        CommandScheduler.getInstance().schedule(container.getAutonomousCommand());
    }
    @Override public void teleopInit() {
        CommandScheduler.getInstance().cancelAll();
        container.teleopInit();
    }
    @Override public void utilityInit() {
        CommandScheduler.getInstance().cancelAll();
        container.disabledInit();
    }
}
