# `yacsim.commands3`

Public API types in `yacsim.commands3` (4 types).

## `CadCollisionTriggers` (`class`)

WPILib Commands v3 `Trigger` factories for simulated CAD collisions and FRC extension envelope violations.

**Key constructors and methods:**

- `Trigger onAnyCollision(CadRobotSimulator simulator)`
- `Trigger onCollisionBetween( CadRobotSimulator simulator, String componentA, String componentB)`
- `Trigger onExtensionViolation(CadRobotSimulator simulator)`

## `CadRobotMechanism` (`class`)

WPILib Commands v3 wrapper around `CadRobotSimulator`, following the YAMS 2027 Commands v3 lifecycle where `Robot.robotPeriodic()` calls `#periodic()` and `Robot.simulationInit()` schedules `#simulationPeriodic()`.

**Key constructors and methods:**

- `CadRobotMechanism(Mechanism mechanism, CadRobotConfig config)`
- `CadRobotMechanism(Mechanism mechanism, CadRobotSimulator simulator)`
- `void periodic()`
- `void simulationPeriodic()`
- `Mechanism getMechanism()`
- `CadRobotSimulator getSimulator()`
- `CadRobotMechanism startSimNotifier()`
- `CadRobotMechanism startSimNotifier(double periodSeconds)`
- `void close()`

## `YacSimYamsFactory` (`class`)

Seamless pass-through factory bridging YAMS 2027 mechanism configs directly to YACSim 3D CAD simulation while remaining zero-overhead and optional on real robots. On a real robot (`RobotBase#isReal()`), `#fromUrdfOrZip(Path)` and `#fromManifest(Path)` skip...

**Key constructors and methods:**

- `YacSimYamsFactory passthrough()`
- `YacSimYamsFactory of(CadRobotConfig cadConfig)`
- `YacSimYamsFactory of( CadRobotConfig cadConfig, BooleanSupplier isSimulationSupplier)`
- `YacSimYamsFactory fromUrdfOrZip(Path urdfOrZipPath)`
- `YacSimYamsFactory fromUrdfOrZip(Path urdfOrZipPath, CadUrdfOptions options)`
- `YacSimYamsFactory fromManifest(Path manifestPath)`
- `YacSimYamsFactory withPublishOnRealRobot(boolean enabled)`
- `boolean isSimulationActive()`
- `Arm createArm(String jointName, ArmConfig config, SmartMotorController motor)`
- `Elevator createElevator( String jointName, ElevatorConfig config, SmartMotorController motor)`
- `Pivot createPivot(String jointName, PivotConfig config, SmartMotorController motor)`
- `FlyWheel createFlyWheel( String jointName, FlyWheelConfig config, SmartMotorController motor)`
- `SwerveDrive attachSwerve( SwerveDrive drive, CadAssetConfig steerForkAsset, CadAssetConfig wheelAsset, double wheelRa...`
- `T registerComponent( String jointOrLinkName, T mechanism, Supplier<Pose3d> localPoseSupplier, Runnable simIterateHook...`
- `Optional<CadRobotSimulator> startSimulator()`
- `Optional<CadRobotSimulator> startSimulator(boolean enableNetworkTables)`
- `void simIterate()`
- `void updateTelemetry()`

## `YamsCommands3Bridge` (`class`)

Direct WPILib Commands v3 adapters connecting YAMS 2027 mechanisms (`Arm`, `Elevator`, and `Pivot`) to YACSim `Pose3d` suppliers without hand-written pose math.

**Key constructors and methods:**

- `Supplier<Pose3d> fromYamsArm( Arm arm, Translation3d pivotMeters, MotionAxis rotationAxis)`
- `Supplier<Pose3d> fromYamsArm( Arm arm, Translation3d pivotMeters, MotionAxis rotationAxis, boolean inverted)`
- `Supplier<Pose3d> fromYamsArm( Arm arm, Translation3d pivotMeters, MotionAxis rotationAxis, boolean inverted, Transfor...`
- `Supplier<Pose3d> fromYamsElevator( Elevator elevator, Translation3d baseMeters, MotionAxis translationAxis)`
- `Supplier<Pose3d> fromYamsElevator( Elevator elevator, Translation3d baseMeters, MotionAxis translationAxis, boolean i...`
- `Supplier<Pose3d> fromYamsElevator( Elevator elevator, Translation3d baseMeters, MotionAxis translationAxis, boolean i...`
- `Supplier<Pose3d> fromYamsPivot( Pivot pivot, Translation3d pivotMeters, MotionAxis rotationAxis)`
- `Supplier<Pose3d> fromYamsPivot( Pivot pivot, Translation3d pivotMeters, MotionAxis rotationAxis, boolean inverted)`
- `Supplier<Pose3d> fromYamsPivot( Pivot pivot, Translation3d pivotMeters, MotionAxis rotationAxis, boolean inverted, Tr...`
- `List<Supplier<Pose3d>> fromCascadingElevator( Elevator elevator, int stageCount, Translation3d baseMeters, MotionAxis...`
- `Supplier<Pose3d> fromFourBar( Arm arm, Translation3d pivotMeters, double armLengthMeters, MotionAxis rotationAxis)`
- `Supplier<Pose3d> fromFourBar( Arm arm, Translation3d pivotMeters, double armLengthMeters, MotionAxis rotationAxis, bo...`
- `CadDrivetrainConfig fromYamsSwerve( SwerveDrive drive, CadAssetConfig chassisAsset, CadAssetConfig steerForkAsset, Ca...`
- `Supplier<Pose3d> fromYamsFlyWheel(FlyWheel flywheel, Transform3d cadMountOffset)`
- `Supplier<Pose3d> fromYamsMechanism(Arm arm)`
- `Supplier<Pose3d> fromYamsMechanism(Arm arm, Transform3d cadMountOffset)`
- `Supplier<Pose3d> fromYamsMechanism(Elevator elevator)`
- `Supplier<Pose3d> fromYamsMechanism(Elevator elevator, Transform3d cadMountOffset)`
