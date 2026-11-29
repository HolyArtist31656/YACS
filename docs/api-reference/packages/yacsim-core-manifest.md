# `yacsim.core.manifest`

Public API types in `yacsim.core.manifest` (7 types).

## `CadJointManifest` (`record`)

CAD-extracted kinematic joint definition inside a `CadRobotManifest`, bridging CAD mate geometry, hard/soft limits, wheel radii, and axis inertia directly into YAMS 2027 and YACSim.

**Key constructors and methods:**

- `Angle minLimitAngle()`
- `Angle maxLimitAngle()`
- `Angle softMinLimitAngle()`
- `Angle softMaxLimitAngle()`
- `Angle startingAngle()`
- `Distance minLimitDistance()`
- `Distance maxLimitDistance()`
- `Distance softMinLimitDistance()`
- `Distance softMaxLimitDistance()`
- `Distance startingDistance()`
- `Distance length()`
- `Distance wheelRadius()`
- `Distance wheelDiameter()`
- `MomentOfInertia momentOfInertia()`
- `Angle minLimitAngleOr(Angle fallback)`
- `Angle maxLimitAngleOr(Angle fallback)`
- `Angle softMinLimitAngleOr(Angle fallback)`
- `Angle softMaxLimitAngleOr(Angle fallback)`

## `CadJointType` (`enum`)

Kinematic joint classification used in `yacsim-robot.json` manifests and imported URDF robot descriptions.

**Key constructors and methods:**

- `CadJointType fromString(String raw)`

## `CadLinkManifest` (`record`)

CAD-extracted rigid body (link) definition inside a `CadRobotManifest`, holding visual mesh path, AdvantageScope zeroing transforms, collision flags, and optional exact CAD mass/inertia properties.

**Key constructors and methods:**

- `boolean hasMesh()`
- `CadAssetConfig toCadAssetConfig(Path baseDir)`

## `CadManifestLoader` (`class`)

Zero-dependency loader and serializer for `yacsim-robot.json` CAD manifests and standard URDF (`.urdf` / `.xml`) robot descriptions. Uses `MinimalJson` for JSON and the JDK's built-in XXE-hardened `DocumentBuilderFactory` for URDF XML so zero third-party...

**Key constructors and methods:**

- `CadRobotManifest loadJson(Path manifestPath)`
- `CadRobotManifest parseJson(String jsonText)`
- `Path resolveUrdfBaseDir(Path urdfPath)`
- `CadRobotManifest loadUrdf(Path urdfPath)`
- `CadRobotManifest loadUrdf(Path urdfPath, Path baseDir)`
- `CadRobotManifest loadUrdf( Path urdfPath, Path baseDir, CadUrdfOptions options)`
- `UrdfLoadResult loadUrdfZip(Path zipPath)`
- `UrdfLoadResult loadUrdfZip(Path zipPath, CadUrdfOptions options)`
- `UrdfLoadResult loadUrdfZip(Path zipPath, Path extractDir)`
- `UrdfLoadResult loadUrdfZip( Path zipPath, Path extractDir, CadUrdfOptions options)`
- `UrdfLoadResult loadUrdfOrZip(Path path)`
- `UrdfLoadResult loadUrdfOrZip(Path path, CadUrdfOptions options)`
- `String toPrettyJson(CadRobotManifest manifest)`
- `void writeJson(CadRobotManifest manifest, Path outputPath)`

## `CadRobotManifest` (`record`)

Top-level CAD-extracted robot description loaded from `yacsim-robot.json` or imported from a standard URDF XML file. Provides a single source of truth for CAD geometry, exact mass/inertia, kinematic joints, hard/soft limits, wheel radii, and cameras across...

**Key constructors and methods:**

- `String normalizeName(String raw)`
- `Optional<CadLinkManifest> findLink(String linkName)`
- `CadLinkManifest getLink(String linkName)`
- `Optional<CadJointManifest> findJoint(String jointName)`
- `CadJointManifest getJoint(String jointName)`
- `Mass getLinkMass(String linkName)`
- `MomentOfInertia getJointMomentOfInertia(String jointName)`
- `Mass getLinkMassOr(String linkName, Mass fallback)`
- `MomentOfInertia getJointMomentOfInertiaOr(String jointName, MomentOfInertia fallback)`
- `String normalizeCameraName(String raw)`
- `Optional<CadCameraConfig> findCamera(String cameraName)`
- `CadCameraConfig getCamera(String cameraName)`
- `Transform3d getCameraTransform(String cameraName)`
- `Transform3d getCameraTransformOr(String cameraName, Transform3d fallback)`
- `Map<String, Transform3d> getCameraTransforms()`

## `CadUrdfOptions` (`class`)

Fluent code-side options for loading native Onshape (or generic) URDF archives and XML files. Solves real-world FRC CAD export pain points directly in Java - even when the CAD assembly has un-suppressed fasteners, default Onshape mate names (`revolute_1`),...

**Key constructors and methods:**

- `CadUrdfOptions defaults()`
- `CadUrdfOptions recommended()`
- `CadUrdfOptions excludeFasteners(boolean enabled)`
- `CadUrdfOptions disableUnboundCollisions(boolean enabled)`
- `CadUrdfOptions bakeUnboundLinksIntoChassis(boolean enabled)`
- `CadUrdfOptions excludeMeshPatterns(String... patterns)`
- `CadUrdfOptions noSimplifyMeshPatterns(String... patterns)`
- `CadUrdfOptions withJointAlias(String cadJointName, String javaMechanismName)`
- `CadUrdfOptions withJointAliases(Map<String, String> aliases)`
- `CadUrdfOptions keepOnlyJoints(Collection<String> jointNames)`
- `CadUrdfOptions attachLinksToJoint(String jointName, String... linkOrMeshPatterns)`
- `boolean isExcludeFasteners()`
- `boolean isDisableUnboundCollisions()`
- `boolean isBakeUnboundLinksIntoChassis()`
- `List<String> getExcludedMeshPatterns()`
- `List<String> getNoSimplifyMeshPatterns()`
- `Map<String, String> getJointAliases()`
- `Set<String> getKeepOnlyJoints()`

## `YacSimDiagnostic` (`class`)

Startup diagnostic reporter for `CadRobotConfig` and `CadRobotManifest`, helping teams spot CAD-to-code naming mismatches, unbound joints, and active OBB collision counts in one glance.

**Key constructors and methods:**

- `Optional<String> suggestBestJointMatch( String javaMechanismName, List<CadJointManifest> candidates)`
- `String formatReport(CadRobotConfig config)`
- `void printReport(CadRobotConfig config)`
