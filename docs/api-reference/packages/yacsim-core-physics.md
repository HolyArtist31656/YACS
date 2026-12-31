# `yacsim.core.physics`

Public API types in `yacsim.core.physics` (8 types).

## `BoundingBox3d` (`record`)

Immutable axis-aligned 3D bounding box in meters.

**Key constructors and methods:**

- `Translation3d center()`
- `double halfX()`
- `double halfY()`
- `double halfZ()`
- `double sizeX()`
- `double sizeY()`
- `double sizeZ()`
- `BoundingBox3d scaled(double scaleFactor)`
- `BoundingBox3d expandedForExtension(double xyMarginMeters, double maxHeightMeters)`
- `Translation3d[] transformedCorners(Pose3d pose)`

## `CadMassProperties` (`record`)

Immutable mass, center of mass, and six-component inertia tensor (`ixx`, `iyy`, `izz`, `ixy`, `ixz`, `iyz`) for a CAD component, with parallel-axis theorem helpers for seeding YAMS physics simulations.

**Key constructors and methods:**

- `CadMassProperties withTotalMassKg(double targetMassKg)`
- `Mass mass()`
- `double momentOfInertiaAboutPivotKgM2( Translation3d pivotMeters, MotionAxis rotationAxis)`
- `MomentOfInertia momentOfInertiaAboutPivot( Translation3d pivotMeters, MotionAxis rotationAxis)`
- `CadMassProperties fromBoundingBox(BoundingBox3d box, double densityKgPerM3)`

## `CollisionEvent` (`record`)

Immutable record describing a single detected OBB overlap or extension-envelope breach.

**Key constructors and methods:**

- `boolean involves(String name)`

## `DynamicWeightTransferModel` (`class`)

Quasi-static 4-corner normal-load weight-transfer model for FRC swerve drivetrains. Computes front-left, front-right, back-left, and back-right wheel normal loads from dynamic center-of-gravity coordinates (including moving elevators/arms), chassis planar...

**Key constructors and methods:**

- `DynamicWeightTransferModel(double wheelbaseMeters, double trackwidthMeters)`
- `CornerLoads compute( double totalMassKg, Translation3d cgRobotFrameMeters, double accelXMps2, double accelYMps2, doub...`
- `double getWheelbaseMeters()`
- `double getTrackwidthMeters()`

## `ObbCollisionDetector` (`class`)

Allocation-free 15-axis Separating Axis Theorem (SAT) collision detector with bounding-sphere broadphase rejection for oriented bounding boxes (OBBs) and robot extension envelopes.

**Key constructors and methods:**

- `double boundingSphereRadius(BoundingBox3d box)`
- `boolean spheresOverlap( BoundingBox3d boxA, Pose3d poseA, BoundingBox3d boxB, Pose3d poseB)`
- `OptionalDouble testObbCollision( BoundingBox3d boxA, Pose3d poseA, BoundingBox3d boxB, Pose3d poseB)`
- `OptionalDouble testEnvelopeViolation( BoundingBox3d componentBox, Pose3d componentPose, BoundingBox3d allowedEnvelope)`
- `OptionalDouble testMultiObbCollision( List<BoundingBox3d> boxesA, Pose3d poseA, List<BoundingBox3d> boxesB, Pose3d po...`
- `OptionalDouble testMultiEnvelopeViolation( List<BoundingBox3d> boxes, Pose3d componentPose, BoundingBox3d allowedEnve...`

## `PathTrajectoryValidator` (`class`)

Validates sampled trajectories (from YAPL, Choreo, PathPlanner, or BLine) against dynamic CG weight transfer, tire traction limits, and field terrain heightmaps without coupling YACSim to any pathing library JAR.

**Key constructors and methods:**

- `PathTrajectoryValidator( DynamicWeightTransferModel weightTransfer, TireSlipCurveModel tireModel, TerrainBumpHeightmap terrain)`
- `ValidationReport validate( List<TrajectoryWaypoint> samples, double totalMassKg, Translation3d cgRobotFrameMeters, Va...`

## `TerrainBumpHeightmap` (`class`)

Analytic 2D field terrain heightmap for FRC bumps, cable protectors, and scoring ramps. Evaluates floor elevation, local pitch/roll tilt, and 6-DoF chassis pose projection from four wheel-contact elevations.

**Key constructors and methods:**

- `TerrainBumpHeightmap addFeature(TerrainFeature feature)`
- `TerrainBumpHeightmap addCableProtector( String name, double minX, double minY, double maxX, double maxY, double heigh...`
- `TerrainBumpHeightmap addRampX( String name, double minX, double minY, double maxX, double maxY, double topHeightMeters)`
- `double heightAt(double xMeters, double yMeters)`
- `ChassisTerrainSample projectPoseToTerrain( Pose2d pose2d, double wheelbaseMeters, double trackwidthMeters)`
- `List<TerrainFeature> getFeatures()`

## `TireSlipCurveModel` (`class`)

Simplified Pacejka Magic-Formula tire traction model for FRC swerve treads on competition carpet, capturing peak static grip and post-peak kinetic slip drop-off.

**Key constructors and methods:**

- `TireSlipCurveModel(TreadPreset preset)`
- `TireSlipCurveModel(TireConfig config)`
- `double frictionCoefficient(double slipRatio)`
- `double maxTractionForceNewtons(double normalLoadNewtons, double slipRatio)`
- `double peakTractionForceNewtons(double normalLoadNewtons)`
- `double clampWheelForceNewtons( double normalLoadNewtons, double requestedForceNewtons, double slipRatio)`
- `TireConfig getConfig()`
