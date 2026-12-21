# 2027 robot base

Drivetrain control, odometry, simulated IO, and position-based autonomous following are ported from the 2026 offseason robot. The gyro mount, CAN IDs, inversions and controller tuning are retained from that project. The chassis is rectangular (2025 training robot: 32 in long, 26 in wide; module centers 2.625 in from each edge). SDS MK5 R2 drive ratio is 6.03:1; the 2026 MK5 steering ratio of 26.09:1 and configured 4.54 m/s speed limit are retained.

- **Teleop:** Xbox controller on port 0, field-centric left stick/rotation right stick; View resets heading.
- **Superstructure:** wanted/current state framework (`IDLE`, `DEFAULT`). No 2026 scoring mechanisms or bindings.
- **Autonomous:** drop Choreo swerve `.traj` files into `src/main/deploy/choreo/`. Valid files are discovered and their follower commands built at startup, sorted by name in `Auto Chooser`. `Nothing` is the default. Paths execute as authored until field dimensions and symmetry are configured in `Constants.Field`. Name suppliers for future game-specific event commands can be registered in `RobotContainer.bindAutoEvents()` before path construction. No 2026 trajectories were copied.
- **Camera localization:** no camera hardware, AprilTag field layout, Limelight or PhotonVision code is configured. Wheel/gyro odometry runs independently.

Java 25 / WPILib 2027 alpha 8 and the existing 2027 vendor dependencies are preserved. Verify the physical CAN configuration, encoder zeroing, gyro orientation, wheel direction, speed/current limits and gains on the new chassis before enabled operation.
