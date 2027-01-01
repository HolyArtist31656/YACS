---
description: Describe your CAD robot and run the simulation.
icon: robot
---

# yacsim.core.model

Start here. You load a `CadRobotConfig`, connect your mechanisms and give it to a `CadRobotSimulator`. The tutorial [Your first CAD simulation](../../documentation/tutorials/first-cad-sim/README.md) shows every step.

* [`CadRobotConfig`](#cadrobotconfig): Describes the robot.
* [`CadRobotSimulator`](#cadrobotsimulator): Runs it.
* [`CadComponentConfig`](#cadcomponentconfig): One moving part.
* [`CadRollerTelemetryConfig`](#cadrollertelemetryconfig): Speed topics for a roller.
* [`CadMassPropertiesValidator`](#cadmasspropertiesvalidator): Stops bad mass values early.

## CadRobotConfig

**Load a robot**

* **`fromManifest(manifestPath)`**: Reads a `yacsim-robot.json` file.
* **`fromManifest(manifest, baseDir)`**: Uses a manifest you already loaded.
* **`fromUrdfOrZip(path)`**: Reads a URDF file, a folder or a `.zip`. An overload takes `options`.
* **`fromUrdf(urdfPath)`**: Reads only a `.urdf` file. An overload takes `options`.
* **`fromUrdfZip(zipPath)`**: Reads only a `.zip`. Overloads take `extractDir`, `options` or both.
* **`fromAdvantageScopeDir(robotAssetDir)`**: Reads a `Robot_` folder made for AdvantageScope.
* **`new CadRobotConfig(robotName)`**: Starts empty. Add every part in code.

**Connect parts to your code**

* **`withComponentPoseSupplier(componentName, poseSupplier)`**: Moves the part with this name.
* **`withComponentPoseSupplier(componentName, poseSupplier, allowCollisionReenable)`**: Use `false` for rollers, so they stay out of collision checks.
* **`withComponentPoseSupplier(index, poseSupplier)`**: Moves a part by its number, starting at 0.
* **`withComponentPoseSupplier(index, newName, poseSupplier)`**: Also gives it a new name.
* **`withDrivetrainPoseSupplier(s)`**: Moves the robot on the field.
* **`withDrivetrain(cfg)`**: Adds a chassis with wheels.
* **`withSimTruthPoseSupplier(s)`**: Also publishes the simulation's exact 3D pose.
* **`withSimTruthPose2dSupplier(s)`**: The same with a 2D pose.

**Add parts in code**

* **`withChassisAsset(a)`**: The chassis model.
* **`addComponent(c)`**: A moving part.
* **`addCamera(camera)`**: A camera for AdvantageScope. An overload takes the five camera values.
* **`addRollerTelemetry(rollerConfig)`**: Speed topics for a roller. An overload takes `name`, `angularVelocitySupplier` and `wheelRadiusMeters`.

**Collisions**

* **`withCollisionChecking(e)`**: Turns all checks on or off. On by default.
* **`ignoreRestingOverlaps()`**: Ignores parts that already touch at the start.
* **`withIgnoreRestingOverlaps(enabled)`**: The same as an on or off setting.
* **`ignoreCollisionPair(componentA, componentB)`**: Never reports these two parts.
* **`withExtensionMargin(xyMarginMeters, maxHeightMeters)`**: Largest allowed robot size, measured from the chassis.
* **`withExtensionEnvelope(b)`**: Largest allowed robot size as your own box.

**AdvantageScope and logging**

* **`withAutoInstallToAdvantageScope()`**: Copies the robot model into AdvantageScope when the simulator starts. An overload takes `enabled`.
* **`withAdvantageScopeExportDir(p)`**: Writes the robot folder somewhere else.
* **`autoGroundChassis()`**: Puts the lowest point of the chassis on the floor.
* **`withAutoGroundChassis(enabled)`**: The same as an on or off setting.
* **`withDisableAdvantageScopeSimplification(d)`**: Use `true` to keep every triangle.
* **`withTelemetryTable(t)`**: Name of the NetworkTables table. Default `YACSim`.
* **`withDataLogEnabled(enabled)`**: Also writes to the robot log. Off by default.

**Getters and checks:** `getRobotName()`, `getManifest()`, `getDrivetrainConfig()`, `getChassisAsset()`, `getComponents()`, `getAllArticulatedComponents()`, `getComponentPoseSupplier(componentName)`, `getDrivetrainPoseSupplier()`, `getSimTruthPoseSupplier()`, `getTelemetryTable()`, `getAdvantageScopeOutputDir()`, `getExtensionEnvelope()`, `getExtensionXyMarginMeters()`, `getExtensionMaxHeightMeters()`, `getCameras()`, `getRollerTelemetries()`, `hasComponent(componentName)`, `isComponentBound(componentName)`, `markComponentBound(componentName)`, `isCollisionPairIgnored(componentA, componentB)`, `isDataLogEnabled()`, `isCollisionCheckingEnabled()`, `isIgnoreRestingOverlapsEnabled()`, `isDisableAdvantageScopeSimplification()`, `isAutoInstallToAdvantageScopeEnabled()`, `isAutoGroundChassisEnabled()`.

## CadRobotSimulator

* **`new CadRobotSimulator(config)`**: Loads the models and publishes to NetworkTables.
* **`new CadRobotSimulator(config, enableNetworkTables)`**: Use `false` in unit tests.
* **`simIterate()`**: Reads every pose and checks for collisions. Call it in `simulationPeriodic()`.
* **`updateTelemetry()`**: Publishes the result. Call it after `simIterate()`.
* **`close()`**: Closes the topics.

**Collisions in the last step**

* **`hasAnyCollision()`**: `true` for any collision or a robot that is too big.
* **`hasCollisionBetween(a, b)`**: `true` if these two parts collide.
* **`hasExtensionViolation()`**: `true` if a part is outside the allowed size.
* **`getLatestCollisions()`**: Every collision, as a list of `CollisionEvent`.
* **`getAutoIgnoredRestingPairs()`**: Pairs ignored because they touched at the start.

**CAD values**

* **`getChassisMetadata()`**: What was found in the chassis file.
* **`getComponentMetadata(name)`**: What was found in a part's file.
* **`getComponentMassProperties(name)`**: Mass and inertia of a part.
* **`getResolvedExtensionEnvelope()`**: The allowed size that is used.
* **`getChassisGroundOffsetMeters()`**: How far the chassis was moved to reach the floor.
* **`getTotalTriangleCount()`**: Triangles in all models.

**Latest poses:** `getLatestRobotPose2d()`, `getLatestRobotPose3d()`, `getLatestSimTruthPose3d()`, `getLatestComponentPoses()`, `getLatestRollerVelocitiesRadPerSec()`.

## CadComponentConfig

* **`new CadComponentConfig(name, assetConfig)`**: One part and its model.
* **`withPoseSupplier(s)`**: A function that returns where the part is on the robot.
* **`withParentComponent(p)`**: The name of the part it is mounted on.
* **`withCollisionEnabled(e)`**: Check this part. On by default.

**Getters:** `getName()`, `getAssetConfig()`, `getPoseSupplier()`, `getParentComponentName()`, `isCollisionEnabled()`.

## CadRollerTelemetryConfig

* **`name`**: The name in the topic.
* **`angularVelocitySupplier`**: A function that returns the speed.
* **`wheelRadiusMeters`**: Radius, to calculate the speed at the surface.

## CadMassPropertiesValidator

Checks mass values from CAD before a physics step uses them. Every method throws an `IllegalArgumentException` at once if a real object cannot have the values.

* **`validate(properties)`**: Checks the mass, the center of mass and the three moments of a `CadMassProperties`.
* **`validate(properties, centerOfMassBounds)`**: The same, and the center of mass must be inside the box.
* **`requirePositiveFiniteMass(massKilograms)`**: The mass must be more than zero and a real number.
* **`requireFiniteCenterOfMass(centerOfMassMeters)`**: No coordinate can be `NaN` or infinite.
* **`requireCenterOfMassWithin(centerOfMassMeters, bounds)`**: The center of mass must be inside the box. A point on the edge is allowed.
* **`requirePrincipalTriangleInequality(ixxKgM2, iyyKgM2, izzKgM2)`**: Each moment must be more than zero, and `Ixx + Iyy >= Izz`, `Iyy + Izz >= Ixx` and `Izz + Ixx >= Iyy`.
* **`requireSymmetricInertiaTensor(tensorKgM2)`**: Checks a full 3x3 tensor. It must be symmetric and positive-definite, and its principal moments must pass the triangle check. It returns the principal moments from small to large.

A thin plate has `Izz` exactly equal to `Ixx + Iyy`. Small rounding from CAD is allowed by `RELATIVE_TOLERANCE` (`1e-9`). The box check allows `COM_BOUNDS_TOLERANCE_METERS` (`1e-9` m).
