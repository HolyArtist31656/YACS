# `yacsim.core.yams`

Public API types in `yacsim.core.yams` (2 types).

## `MotionAxis` (`enum`)

Principal robot-frame axis along which a mechanism rotates or translates in WPILib NWU coordinates (X forward / roll, Y left / pitch, Z up / yaw).

**Key constructors and methods:**

- `Rotation3d toRotation3d(double radians)`
- `Translation3d toTranslation3d(double meters)`

## `YamsMechanismBridge` (`class`)

Pose-supplier composition helpers for bridging YAMS mechanism kinematics (angles, linear distances, and parent-child chains) to YACSim articulated CAD components without depending on a specific WPILib command framework.

**Key constructors and methods:**

- `Supplier<Pose3d> fromPoseSupplier( Supplier<Pose3d> yamsPoseSupplier, Transform3d cadMountOffset)`
- `Supplier<Pose3d> chainParentChild( Supplier<Pose3d> parentPoseSupplier, Supplier<Pose3d> childLocalPoseSupplier)`
- `Supplier<Pose3d> fromAngleSupplier( Supplier<Angle> angleSupplier, Translation3d pivotMeters, MotionAxis rotationAxis)`
- `Supplier<Pose3d> fromAngleSupplier( Supplier<Angle> angleSupplier, Translation3d pivotMeters, MotionAxis rotationAxis...`
- `Supplier<Pose3d> fromAngleSupplier( Supplier<Angle> angleSupplier, Translation3d pivotMeters, MotionAxis rotationAxis...`
- `Supplier<Pose3d> fromDistanceSupplier( Supplier<Distance> distanceSupplier, Translation3d baseMeters, MotionAxis tran...`
- `Supplier<Pose3d> fromDistanceSupplier( Supplier<Distance> distanceSupplier, Translation3d baseMeters, MotionAxis tran...`
- `Supplier<Pose3d> fromDistanceSupplier( Supplier<Distance> distanceSupplier, Translation3d baseMeters, MotionAxis tran...`
- `Mass estimateMass(MeshMetadata metadata)`
- `double estimateArmMoiKgM2( MeshMetadata metadata, Translation3d pivotMeters, MotionAxis rotationAxis)`
- `MomentOfInertia estimateArmMoi( MeshMetadata metadata, Translation3d pivotMeters, MotionAxis rotationAxis)`
- `List<Supplier<Pose3d>> fromCascadingElevator( Supplier<Distance> totalHeightSupplier, int stageCount, Translation3d b...`
- `Supplier<Pose3d> fromFourBar( Supplier<Angle> armAngleSupplier, Translation3d pivotMeters, double armLengthMeters, Mo...`
- `Supplier<Pose3d> fromFourBar( Supplier<Angle> armAngleSupplier, Translation3d pivotMeters, double armLengthMeters, Mo...`
- `Supplier<Pose3d> fromSpinningWheel( Supplier<Angle> wheelAngleSupplier, Translation3d axleOriginMeters, MotionAxis sp...`
- `Supplier<Pose3d> fromSpinningWheel( Supplier<Angle> wheelAngleSupplier, Translation3d axleOriginMeters, MotionAxis sp...`
- `Supplier<Pose3d> fromAngularVelocity( Supplier<AngularVelocity> velocitySupplier, Translation3d axleOriginMeters, Mot...`
- `Supplier<Pose3d> fromAngularVelocity( Supplier<AngularVelocity> velocitySupplier, Translation3d axleOriginMeters, Mot...`
