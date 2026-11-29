# `yacsim.core.drivetrain`

Public API types in `yacsim.core.drivetrain` (3 types).

## `CadDrivetrainConfig` (`class`)

CAD configuration for a robot drivetrain chassis, 3D gyro orientation, and articulated swerve modules or differential wheels.

**Key constructors and methods:**

- `CadDrivetrainConfig(CadAssetConfig chassisAsset)`
- `CadDrivetrainConfig withFieldPoseSupplier(Supplier<Pose2d> s)`
- `CadDrivetrainConfig withGyroRotation3dSupplier(Supplier<Rotation3d> s)`
- `CadDrivetrainConfig addSwerveModule(CadSwerveModuleConfig m)`
- `CadDrivetrainConfig addDifferentialWheel( String name, CadAssetConfig wheelAsset, Translation3d mount, double wheelRa...`
- `CadDrivetrainConfig withChassisCollisionEnabled(boolean e)`
- `CadAssetConfig getChassisAsset()`
- `Supplier<Pose2d> getFieldPoseSupplier()`
- `Supplier<Rotation3d> getGyroRotation3dSupplier()`
- `boolean isChassisCollisionEnabled()`
- `List<CadSwerveModuleConfig> getSwerveModules()`
- `Pose3d computeRobotPose3d()`
- `List<CadComponentConfig> toArticulatedComponents()`
- `Optional<CadSwerveModuleConfig> getSwerveModule(String name)`

## `CadSwerveModuleConfig` (`class`)

CAD configuration for a single swerve module, animating both steer-fork yaw and wheel spin from a WPILib `SwerveModulePosition` supplier.

**Key constructors and methods:**

- `CadSwerveModuleConfig(String name, Translation3d mountingLocationMeters)`
- `CadSwerveModuleConfig withWheelRadiusMeters(double r)`
- `CadSwerveModuleConfig withSteerForkAsset(CadAssetConfig a)`
- `CadSwerveModuleConfig withWheelAsset(CadAssetConfig a)`
- `CadSwerveModuleConfig withModulePositionSupplier(Supplier<SwerveModulePosition> s)`
- `String getName()`
- `Translation3d getMountingLocationMeters()`
- `double getWheelRadiusMeters()`
- `Optional<CadAssetConfig> getSteerForkAsset()`
- `Optional<CadAssetConfig> getWheelAsset()`
- `Pose3d computeSteerForkPose3d()`
- `Pose3d computeWheelPose3d()`
- `List<CadComponentConfig> toCadComponents()`

## `YamsDrivetrainBridge` (`class`)

Factory helpers for bridging a YAMS swerve drivetrain directly into `CadDrivetrainConfig`.

**Key constructors and methods:**

- `CadDrivetrainConfig fromYamsSwerve( CadAssetConfig chassisAsset, CadAssetConfig steerForkAsset, CadAssetConfig wheelA...`
