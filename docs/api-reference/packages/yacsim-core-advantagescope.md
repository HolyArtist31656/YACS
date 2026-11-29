# `yacsim.core.advantagescope`

Public API types in `yacsim.core.advantagescope` (3 types).

## `AdvantageScopeConfigGenerator` (`class`)

Generates AdvantageScope `config.json` files, exports `Robot_<Name>` custom asset bundles, and supports direct OS-aware installation into AdvantageScope's User Assets directory.

**Key constructors and methods:**

- `Optional<Path> resolveDefaultUserAssetsDir()`
- `String buildConfigJson(CadRobotConfig robotConfig)`
- `String buildConfigJson(CadRobotConfig robotConfig, double chassisGroundOffsetZ)`
- `Path exportAssetBundle(CadRobotConfig robotConfig, Path parentAssetsDir)`
- `Path exportAssetBundle( CadRobotConfig robotConfig, Path parentAssetsDir, double chassisGroundOffsetZ)`
- `Optional<Path> installToAdvantageScope(CadRobotConfig robotConfig)`
- `Optional<Path> installToAdvantageScope( CadRobotConfig robotConfig, double chassisGroundOffsetZ)`
- `String buildStarterLayoutJson(CadRobotConfig robotConfig)`
- `Path exportStarterLayout(CadRobotConfig robotConfig, Path outputFile)`

## `AdvantageScopePublisher` (`class`)

Publishes YACSim robot poses, optional ground-truth simulation poses (`SimTruthPose3d`), articulated component poses, OBB collision telemetry, and spinning roller/flywheel telemetry to NetworkTables 4 and (optionally) directly to WPILib `DataLog` for...

**Key constructors and methods:**

- `AdvantageScopePublisher(String rootTableName)`
- `AdvantageScopePublisher(String rootTableName, List<CadRollerTelemetryConfig> rollers)`
- `AdvantageScopePublisher( String rootTableName, List<CadRollerTelemetryConfig> rollers, boolean enableDataLog, boolean publishSimTruthPose)`
- `void publish( Pose2d robotPose, Pose3d robotPose3d, Pose3d[] componentPoses, List<CollisionEvent> collisions)`
- `void publish( Pose2d robotPose, Pose3d robotPose3d, Pose3d[] componentPoses, List<CollisionEvent> collisions, Map<Str...`
- `void publish( Pose2d robotPose, Pose3d robotPose3d, Pose3d simTruthPose3d, Pose3d[] componentPoses, List<CollisionEve...`
- `void close()`

## `CadCameraConfig` (`record`)

AdvantageScope 3D camera frustum definition exported into the `cameras` array of `config.json`.
