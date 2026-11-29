# `yacsim.core.model`

Public API types in `yacsim.core.model` (4 types).

## `CadComponentConfig` (`class`)

Configuration for a single articulated CAD mechanism component (such as an arm, hood, elevator carriage, or intake).

**Key constructors and methods:**

- `CadComponentConfig(String name, CadAssetConfig assetConfig)`
- `CadComponentConfig withPoseSupplier(Supplier<Pose3d> s)`
- `CadComponentConfig withParentComponent(String p)`
- `CadComponentConfig withCollisionEnabled(boolean e)`
- `String getName()`
- `CadAssetConfig getAssetConfig()`
- `Supplier<Pose3d> getPoseSupplier()`
- `Optional<String> getParentComponentName()`
- `boolean isCollisionEnabled()`

## `CadRobotConfig` (`class`)

Top-level fluent configuration for a simulated CAD robot, combining chassis, drivetrain, articulated components, OBB collision rules, and AdvantageScope export settings.

**Key constructors and methods:**

- `CadRobotConfig(String robotName)`
- `CadRobotConfig withDrivetrain(CadDrivetrainConfig cfg)`
- `CadRobotConfig withChassisAsset(CadAssetConfig a)`
- `CadRobotConfig addComponent(CadComponentConfig c)`
- `CadRobotConfig withDrivetrainPoseSupplier(Supplier<Pose2d> s)`
- `CadRobotConfig withSimTruthPoseSupplier(Supplier<Pose3d> s)`
- `CadRobotConfig withSimTruthPose2dSupplier(Supplier<Pose2d> s)`
- `CadRobotConfig withDataLogEnabled(boolean enabled)`
- `CadRobotConfig withTelemetryTable(String t)`
- `CadRobotConfig withAdvantageScopeExportDir(Path p)`
- `CadRobotConfig withExtensionEnvelope(BoundingBox3d b)`
- `CadRobotConfig withExtensionMargin(double xyMarginMeters, double maxHeightMeters)`
- `CadRobotConfig withCollisionChecking(boolean e)`
- `CadRobotConfig ignoreRestingOverlaps()`
- `CadRobotConfig withIgnoreRestingOverlaps(boolean enabled)`
- `CadRobotConfig ignoreCollisionPair(String componentA, String componentB)`
- `boolean isCollisionPairIgnored(String componentA, String componentB)`
- `CadRobotConfig withDisableAdvantageScopeSimplification(boolean d)`

## `CadRobotSimulator` (`class`)

Core thread-safe 3D CAD simulation engine. Uses a lock-free `volatile SimSnapshot` record so `#simIterate()` can run on a high-rate `Notifier` thread while `#updateTelemetry()` publishes consistent snapshots on the 50 Hz main robot thread.

**Key constructors and methods:**

- `CadRobotSimulator(CadRobotConfig config, boolean enableNetworkTables)`
- `CadRobotSimulator(CadRobotConfig config)`
- `void simIterate()`
- `void updateTelemetry()`
- `Optional<MeshMetadata> getChassisMetadata()`
- `Optional<MeshMetadata> getComponentMetadata(String name)`
- `Optional<CadMassProperties> getComponentMassProperties(String name)`
- `Optional<BoundingBox3d> getResolvedExtensionEnvelope()`
- `Set<String> getAutoIgnoredRestingPairs()`
- `double getChassisGroundOffsetMeters()`
- `Map<String, Double> getLatestRollerVelocitiesRadPerSec()`
- `Pose2d getLatestRobotPose2d()`
- `Pose3d getLatestRobotPose3d()`
- `Optional<Pose3d> getLatestSimTruthPose3d()`
- `Pose3d[] getLatestComponentPoses()`
- `List<CollisionEvent> getLatestCollisions()`
- `boolean hasAnyCollision()`
- `boolean hasCollisionBetween(String a, String b)`

## `CadRollerTelemetryConfig` (`record`)

Configuration for publishing live spinning-wheel, roller, or flywheel telemetry (`VelocityRPM`, `SurfaceSpeedMPS`, and `Spinning`) under `/<telemetryTable>/Rollers/<name>/`. Useful both alongside separate spinning `.glb` meshes and when rollers are...
