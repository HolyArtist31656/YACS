---
description: Read robot files from Onshape or a URDF export.
icon: file-code
---

# yacsim.core.manifest

A **manifest** is the `yacsim-robot.json` file that describes your robot's parts. Its fields are explained in [File formats and topics](../../documentation/reference/manifest-and-physics-reference.md).

* [`CadManifestLoader`](#cadmanifestloader): Reads the files.
* [`CadRobotManifest`](#cadrobotmanifest): The whole robot.
* [`CadLinkManifest`](#cadlinkmanifest): One part.
* [`CadJointManifest`](#cadjointmanifest): One joint between two parts.
* [`CadJointType`](#cadjointtype): The kinds of joints.
* [`CadUrdfOptions`](#cadurdfoptions): Cleans up a URDF export.
* [`YacSimDiagnostic`](#yacsimdiagnostic): Shows what is not connected.
* [`MechanismTreeCycleValidator`](#mechanismtreecyclevalidator): Checks how the parts are connected.

## CadManifestLoader

Most teams use `CadRobotConfig.fromManifest(...)` or `CadRobotConfig.fromUrdfOrZip(...)`, which call these methods.

**JSON**

* **`loadJson(manifestPath)`**: Reads a `yacsim-robot.json` file.
* **`parseJson(jsonText)`**: Reads the same data from text.
* **`writeJson(manifest, outputPath)`**: Saves a manifest.
* **`toPrettyJson(manifest)`**: Returns the text.

**URDF**

A URDF file is a robot description that many CAD programs can export.

* **`loadUrdf(urdfPath)`**: Reads a `.urdf` file.
* **`loadUrdf(urdfPath, baseDir)`**: Says where the model files are.
* **`loadUrdf(urdfPath, baseDir, options)`**: Also uses `CadUrdfOptions`.
* **`loadUrdfZip(zipPath)`**: Unpacks a `.zip` and reads it. Overloads take `extractDir`, `options` or both.
* **`loadUrdfOrZip(path)`**: Finds out if it is a file, a folder or a `.zip`. An overload takes `options`.
* **`resolveUrdfBaseDir(urdfPath)`**: Finds the folder with the model files.

### UrdfLoadResult

* **`manifest`**: The robot.
* **`baseDir`**: The folder with the model files.

## CadRobotManifest

**Find parts and joints**

Names match even if upper case, spaces, `_` or `-` differ. A `yacsim_` in front is ignored.

* **`getJoint(jointName)`**: Returns a joint. The error for a wrong name lists the names that exist.
* **`findJoint(jointName)`**: Returns an empty `Optional` instead of an error.
* **`getLink(linkName)`**, **`findLink(linkName)`**: The same for parts.
* **`getCamera(cameraName)`**, **`findCamera(cameraName)`**: The same for cameras.

**Values for your robot code**

* **`getLinkMass(linkName)`**: Mass of a part as a WPILib `Mass`.
* **`getLinkMassOr(linkName, fallback)`**: Uses `fallback` if CAD has no mass.
* **`getJointMomentOfInertia(jointName)`**: How hard the joint is to spin, as a WPILib `MomentOfInertia`.
* **`getJointMomentOfInertiaOr(jointName, fallback)`**: Uses `fallback` if it is missing.
* **`getCameraTransform(cameraName)`**: Where a camera sits on the robot.
* **`getCameraTransformOr(cameraName, fallback)`**: Uses `fallback` if there is no such camera.
* **`getCameraTransforms()`**: Every camera name with its position.

**Record values**

* **`schemaVersion`**: File version. Now `"1.0"` (`CURRENT_SCHEMA_VERSION`).
* **`robotName`**: The name of the robot.
* **`sourceUrl`**: Link to the CAD document, if known.
* **`extensionXyMarginMeters`**: How far parts may reach past the chassis.
* **`extensionMaxHeightMeters`**: Highest allowed point.
* **`ignoreRestingOverlaps`**: Ignore parts that already touch at the start.
* **`autoGroundChassis`**: Put the chassis on the floor.
* **`disableAdvantageScopeSimplification`**: Keep every triangle.
* **`chassis`**, **`links`**, **`joints`**, **`cameras`**: The parts of the robot.

**Helpers:** `normalizeName(raw)` and `normalizeCameraName(raw)` return the short form used to compare names.

## CadLinkManifest

One part of the robot.

* **`name`**: The name of the part.
* **`meshFile`**: Its model file.
* **`unitScaleToMeters`**: Meters per unit in that file.
* **`zeroedPositionMeters`**, **`zeroedRotations`**: How to move the model to its zero position.
* **`massProperties`**: Mass and inertia from CAD.
* **`collisionEnabled`**: Check this part for collisions.

**Methods:** `hasMesh()` says if there is a model file. `toCadAssetConfig(baseDir)` turns the part into a `CadAssetConfig`.

## CadJointManifest

One joint. Angles are in radians and lengths in meters.

* **`name`**, **`type`**: The name and the `CadJointType`.
* **`parentLink`**, **`childLink`**: The two parts it connects. The child moves.
* **`originMeters`**, **`originRotation`**: Where the joint is.
* **`zeroOffset`**: A fixed shift after the motion.
* **`axis`**: The `MotionAxis` it moves along or around.
* **`inverted`**: `true` reverses the direction.
* **`minLimit`**, **`maxLimit`**: Hard limits.
* **`softMinLimit`**, **`softMaxLimit`**: Software limits.
* **`startingPosition`**: Position at the start.
* **`lengthMeters`**: Length, for example of an arm.
* **`wheelRadiusMeters`**: Radius of a wheel, roller or drum.
* **`momentOfInertiaKgM2`**: How hard it is to spin.

**Values as WPILib units**

These methods return a WPILib `Angle`, `Distance` or `MomentOfInertia` for your YAMS config. Each one also has a version that ends in `Or(fallback)`, which returns `fallback` if the CAD file has no value.

* **Angles**: `minLimitAngle()`, `maxLimitAngle()`, `softMinLimitAngle()`, `softMaxLimitAngle()`, `startingAngle()`.
* **Distances**: `minLimitDistance()`, `maxLimitDistance()`, `softMinLimitDistance()`, `softMaxLimitDistance()`, `startingDistance()`.
* **Sizes**: `length()`, `wheelRadius()`, `wheelDiameter()`.
* **Inertia**: `momentOfInertia()`.

A missing soft limit uses the hard limit. A missing starting position uses the lower limit.

**The `Or` versions:** `minLimitAngleOr(fallback)`, `maxLimitAngleOr(fallback)`, `softMinLimitAngleOr(fallback)`, `softMaxLimitAngleOr(fallback)`, `startingAngleOr(fallback)`, `minLimitDistanceOr(fallback)`, `maxLimitDistanceOr(fallback)`, `softMinLimitDistanceOr(fallback)`, `softMaxLimitDistanceOr(fallback)`, `startingDistanceOr(fallback)`, `lengthOr(fallback)`, `wheelRadiusOr(fallback)`, `wheelDiameterOr(fallback)`, `momentOfInertiaOr(fallback)`.

## CadJointType

* **`FIXED`**: Does not move.
* **`REVOLUTE`**: Turns between two limits, like an arm.
* **`PRISMATIC`**: Slides between two limits, like an elevator.
* **`CONTINUOUS`**: Turns without limits, like a roller.

**Method:** `fromString(raw)` reads one of these words. Upper and lower case both work.

## CadUrdfOptions

Fixes common problems in a URDF export without changing your CAD. For examples, read [How do I load a URDF export?](../../documentation/how-to/load-a-urdf-export.md)

**Start with one of these**

* **`recommended()`**: Skips screws and other small hardware. It checks collisions only for parts you connected.
* **`defaults()`**: Changes nothing in the export.

**Leave parts out**

* **`excludeFasteners(enabled)`**: Skips parts whose name contains a word like `bolt` or `washer`. The full list is `DEFAULT_FASTENER_TOKENS`.
* **`excludeMeshPatterns(patterns)`**: Skips parts whose name contains your text.
* **`keepOnlyJoints(jointNames)`**: Only these joints stay as moving parts.
* **`bakeUnboundLinksIntoChassis(enabled)`**: Together with `keepOnlyJoints`, draws the other parts as part of the chassis.

**Fix names and connections**

* **`withJointAlias(cadJointName, javaMechanismName)`**: Gives a joint a better name.
* **`withJointAliases(aliases)`**: The same for a map of names.
* **`attachLinksToJoint(jointName, linkOrMeshPatterns)`**: Makes parts move with a joint.

**Speed and looks**

* **`disableUnboundCollisions(enabled)`**: Skips collision checks for parts you did not connect.
* **`noSimplifyMeshPatterns(patterns)`**: Keeps every triangle of matching parts in AdvantageScope.

**Getters and checks:** `isExcludeFasteners()`, `isDisableUnboundCollisions()`, `isBakeUnboundLinksIntoChassis()`, `getExcludedMeshPatterns()`, `getNoSimplifyMeshPatterns()`, `getJointAliases()`, `getKeepOnlyJoints()`, `getJointLinkAttachments()`, `findAttachedTargetJoint(linkName, meshFile)`, `resolveJointAlias(rawCadJointName)`, `shouldExcludeMesh(nameOrPath)`, `shouldTagNoSimplify(nameOrPath)`, `isJointAllowed(rawJointName, aliasedJointName)`.

## YacSimDiagnostic

* **`printReport(config)`**: Prints which parts are connected to your code.
* **`formatReport(config)`**: Returns the same text.
* **`suggestBestJointMatch(javaMechanismName, candidates)`**: Finds the CAD joint with the most similar name.

### BindingReport

The result of `YamsCommands3Bridge.autoBind`.

* **`boundNames`**: Mechanisms that found their joint.
* **`unmatchedJavaNames`**: Mechanisms without a joint.
* **`unboundCadJoints`**: Joints without a mechanism.
* **`summaryText`**: A report to print.

**Method:** `allMatched()` is `true` when every mechanism found a joint. You can test it in JUnit.

## MechanismTreeCycleValidator

Checks that the joints form one tree that starts at the chassis. Loading a manifest does not run this check, so call it in a JUnit test.

* **`validate(manifest)`**: Returns a `Report`. `isValid()` is `true` when `issues()` is empty.

Each `Issue` has a `type`, the `names` involved and a `message`. The types are:

* **`CYCLE`**: A part carries itself through one or more joints.
* **`ORPHAN_LINK`**: A part has no joint, or a joint names a parent that does not exist.
* **`MISSING_ROOT`**: The chassis hangs on a joint, or nothing is connected to a chassis.
* **`DUPLICATE_JOINT_NAME`**: Two joints have the same name. Upper case, spaces, `_` and `-` do not count.
* **`MULTIPLE_PARENTS`**: A part hangs on more than one joint.

A part without a joint still loads, and it sits on the chassis. The validator reports it anyway, for example a linkage part that your code moves by its name.
