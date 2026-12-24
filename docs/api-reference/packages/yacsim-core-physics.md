---
description: Collisions, tipping, tire grip, ground height and floor balls.
icon: weight-scale
---

# yacsim.core.physics

**Collisions and mass**

* [`CollisionEvent`](#collisionevent): Two parts that touch.
* [`BoundingBox3d`](#boundingbox3d): A box around a part.
* [`ObbCollisionDetector`](#obbcollisiondetector): Tests if boxes overlap.
* [`CadMassProperties`](#cadmassproperties): Mass, center and inertia.
* [`CadPhysicalSpecExtractor`](#cadphysicalspecextractor): Adds up the mass of all parts.

**Driving**

* [`DynamicWeightTransferModel`](#dynamicweighttransfermodel): Force on each wheel.
* [`TireSlipCurveModel`](#tireslipcurvemodel): Tire grip.
* [`TerrainBumpHeightmap`](#terrainbumpheightmap): Bumps and ramps.
* [`PathTrajectoryValidator`](#pathtrajectoryvalidator): Checks an autonomous path.

**Game pieces on the floor**

* [`FieldOrigin`](#fieldorigin): Where field positions start.
* [`GamePieceArenaPhysicsSim`](#gamepiecearenaphysicssim): Rolls and bounces many balls.
* [`ArenaGamePiecePhysicsConfig`](#arenagamepiecephysicsconfig): Settings for the balls.
* [`IntakeFootprintConfig`](#intakefootprintconfig): Where the intake picks up balls.
* [`RobotBoundaryConfig`](#robotboundaryconfig): Keeps robots on the field.
* [`CorridorShuttlePlanner`](#corridorshuttleplanner): Shoots balls into a landing area.

## CollisionEvent

* **`componentA`**, **`componentB`**: The two parts. One can be `"Chassis"` or `"ExtensionEnvelope"`, which is the allowed robot size.
* **`penetrationDepthMeters`**: How deep they overlap.

**Method:** `involves(name)` is `true` if one of the parts has this name.

## BoundingBox3d

* **`minX`**, **`minY`**, **`minZ`**: The lowest corner in meters.
* **`maxX`**, **`maxY`**, **`maxZ`**: The highest corner in meters.

**Methods**

* **`center()`**: The middle.
* **`sizeX()`**, **`sizeY()`**, **`sizeZ()`**: Full size.
* **`halfX()`**, **`halfY()`**, **`halfZ()`**: Half size.
* **`scaled(scaleFactor)`**: A bigger or smaller copy.
* **`expandedForExtension(xyMarginMeters, maxHeightMeters)`**: A wider copy from the floor up to this height.
* **`transformedCorners(pose)`**: The eight corners after moving the box.

## ObbCollisionDetector

An **OBB** is a box that can be turned in any direction. The results are overlap depths in meters. They are empty if nothing touches.

* **`testObbCollision(boxA, poseA, boxB, poseB)`**: Tests two boxes.
* **`testMultiObbCollision(boxesA, poseA, boxesB, poseB)`**: Tests two parts made of many boxes.
* **`testEnvelopeViolation(componentBox, componentPose, allowedEnvelope)`**: Tests if a box is outside the allowed size.
* **`testMultiEnvelopeViolation(boxes, componentPose, allowedEnvelope)`**: The same for many boxes.
* **`spheresOverlap(boxA, poseA, boxB, poseB)`**: A quick first test.
* **`boundingSphereRadius(box)`**: The radius used in that test.

## CadMassProperties

* **`volumeCubicMeters`**: Volume.
* **`massKilograms`**: Mass.
* **`centerOfMassMeters`**: The balance point.
* **`ixxKgM2`**, **`iyyKgM2`**, **`izzKgM2`**: How hard it is to spin around X, Y and Z.

**Methods**

* **`mass()`**: Mass as a WPILib `Mass`.
* **`momentOfInertiaAboutPivot(pivotMeters, rotationAxis)`**: How hard it is to spin around a joint, as a WPILib `MomentOfInertia`.
* **`momentOfInertiaAboutPivotKgM2(pivotMeters, rotationAxis)`**: The same as a number.
* **`withTotalMassKg(targetMassKg)`**: A copy with another mass.
* **`fromBoundingBox(box, densityKgPerM3)`**: Estimates the values from a solid box.

## CadPhysicalSpecExtractor

* **`combine(components)`**: Adds up a list of `CadMassProperties`. It returns an `ExtractedRobotMassSpec`.
* **`validatePrincipalMoments(ixxKgM2, iyyKgM2, izzKgM2)`**: Throws an error if a real object cannot have these values.
* **`validateInertiaTensor(ixxKgM2, iyyKgM2, izzKgM2, ixyKgM2, ixzKgM2, iyzKgM2)`**: The same check with all six values.

### ExtractedRobotMassSpec

* **`totalMassKg`**: Total mass.
* **`yawMoiKgM2`**: How hard the whole robot is to turn.
* **`compositeCenterOfMassMeters`**: Its balance point.

## DynamicWeightTransferModel

Calculates how hard each wheel presses on the floor. An example is in [Find the tipping point](../../documentation/tutorials/first-cad-sim/step-3-find-the-tipping-point.md).

* **`new DynamicWeightTransferModel(wheelbaseMeters, trackwidthMeters)`**: Distance between the wheels, front to back and left to right.
* **`compute(totalMassKg, cgRobotFrameMeters, accelXMps2, accelYMps2, pitchRad, rollRad)`**: Returns the `CornerLoads` for this acceleration and tilt.

**Getters:** `getWheelbaseMeters()`, `getTrackwidthMeters()`. The constant `GRAVITY_MPS2` is gravity.

### CornerLoads

* **`frontLeftNewtons`**, **`frontRightNewtons`**, **`backLeftNewtons`**, **`backRightNewtons`**: Force on each wheel.
* **`totalNormalNewtons`**: All four together.
* **`tipRiskRatio`**: 0 is safe. At 1 a wheel lifts off.

**Methods:** `minCornerNewtons()` returns the smallest force. `isWheelLifting()` is `true` when a wheel lifts off.

## TireSlipCurveModel

The **slip ratio** says how much the wheel slides. 0 is no slip and 1 is only sliding.

* **`new TireSlipCurveModel(preset)`**: Uses a `TreadPreset`.
* **`new TireSlipCurveModel(config)`**: Uses your own `TireConfig`.
* **`frictionCoefficient(slipRatio)`**: Grip at this slip.
* **`maxTractionForceNewtons(normalLoadNewtons, slipRatio)`**: Largest force at this slip.
* **`peakTractionForceNewtons(normalLoadNewtons)`**: Largest force at the best slip.
* **`clampWheelForceNewtons(normalLoadNewtons, requestedForceNewtons, slipRatio)`**: Limits a force to what the tire can hold.
* **`getConfig()`**: The values in use.

### TreadPreset

| Preset | Best grip | Sliding |
| --- | --- | --- |
| `NITRILE_CARPET` | 1.25 | 0.92 |
| `NEOPRENE_CARPET` | 1.15 | 0.85 |
| `COLSON_CARPET` | 1.00 | 0.76 |
| `WORN_TREAD_CARPET` | 0.82 | 0.62 |

These are typical numbers. Your wheels and carpet can differ. `config()` returns the full `TireConfig`.

### TireConfig

* **`peakMu`**: Best grip.
* **`kineticMu`**: Grip while sliding.
* **`peakSlipRatio`**: Slip at the best grip.
* **`stiffnessB`**, **`shapeC`**: The shape of the grip curve.

## TerrainBumpHeightmap

The height of the floor. An empty map is flat.

* **`addCableProtector(name, minX, minY, maxX, maxY, heightMeters)`**: Adds a round bump.
* **`addRampX(name, minX, minY, maxX, maxY, topHeightMeters)`**: Adds a ramp that rises along X, so toward the blue wall with `CENTER_RED`.
* **`addFeature(feature)`**: Adds any `TerrainFeature`.
* **`heightAt(xMeters, yMeters)`**: Height at one point.
* **`projectPoseToTerrain(pose2d, wheelbaseMeters, trackwidthMeters)`**: Tilts the robot to fit the floor below its four wheels.
* **`getFeatures()`**: Every feature.

### TerrainFeature

* **`name`**: Any name.
* **`shape`**: A `FeatureShape`.
* **`minX`**, **`minY`**, **`maxX`**, **`maxY`**: The area on the field.
* **`peakHeightMeters`**: The highest point.

**Method:** `heightAt(x, y)` returns the height of only this feature.

### FeatureShape

* **`COSINE_BUMP`**: A smooth bump.
* **`LINEAR_RAMP_X`**: A straight ramp.
* **`PLATEAU`**: A flat step.

### ChassisTerrainSample

* **`pose3d`**: The tilted robot pose.
* **`pitchRad`**: Tilt forward or back. Positive is nose down.
* **`rollRad`**: Tilt to the side. Positive is right side down.
* **`meanHeightMeters`**: Average height of the four wheels.

## PathTrajectoryValidator

Checks if a robot can follow a path without tipping or sliding. A full example is in [Check an autonomous path](../../documentation/tutorials/first-cad-sim/step-4-check-an-autonomous-path.md).

* **`new PathTrajectoryValidator(weightTransfer, tireModel, terrain)`**: Uses the three models above.
* **`validate(samples, totalMassKg, cgRobotFrameMeters, limits)`**: Checks every point. It returns a `ValidationReport`.

### TrajectoryWaypoint

* **`timeSeconds`**: Time since the start.
* **`pose`**: Where the robot is on the field.
* **`fieldVelocities`**: Its speed, measured in field directions.

### ValidationLimits

`FRC_DEFAULT` uses 0.85, 0.95 and 22 degrees.

* **`maxTipRiskRatio`**: Largest tip risk.
* **`maxTractionDemandRatio`**: Largest part of the tire grip that a path may use.
* **`maxTerrainTiltDeg`**: Largest tilt in degrees.

### ValidationReport

* **`feasible`**: `true` if the path stays inside every limit.
* **`summary`**: The first problem in words.
* **`firstViolationIndex`**: Number of the first bad point, or -1.
* **`peakLinearAccelMps2`**: Strongest acceleration.
* **`minCornerLoadNewtons`**: Smallest force on a wheel.
* **`peakTipRiskRatio`**: Highest tip risk.
* **`peakTractionDemandRatio`**: Highest share of the tire grip.
* **`maxTerrainTiltDeg`**: Steepest tilt.

## FieldOrigin

Where field positions start. Robots, balls, walls and shots in one simulation have to use the same one.

* **`CENTER_RED`**: The center of the field, with X toward the blue wall. WPILib 2027 uses it, and it is the default. In AdvantageScope, set **Coordinate System** to **Center/Red**.
* **`BLUE`**: The blue corner, with X toward the red wall. WPILib used it up to 2026.

To keep your 2026 numbers, set it in both configs:

```java
GamePieceArenaPhysicsSim balls =
    new GamePieceArenaPhysicsSim(
        ArenaGamePiecePhysicsConfig.builder().fieldOrigin(FieldOrigin.BLUE).build());
RobotBoundaryConfig walls = RobotBoundaryConfig.builder().fieldOrigin(FieldOrigin.BLUE).build();
```

For a field of length `L` and width `W`, a pose `(x, y, heading)` becomes `(L/2 - x, W/2 - y, heading + 180 degrees)`. Field-relative speeds and spins change the sign of X and Y. The same formulas convert back.

**Methods**

* **`convert(value, target, fieldLengthMeters, fieldWidthMeters)`**: Converts a `Translation2d`, `Translation3d`, `Pose2d`, `Pose3d` or `BoundingBox3d` to another origin.
* **`convertDirection(vector, target)`**: Converts a field-relative speed or spin.
* **`minWall(fieldSizeMeters)`**, **`maxWall(fieldSizeMeters)`**: Where the two walls are. Pass the field length for X or the width for Y.

**Constant:** `JSON_KEY` is the name of this setting in `yacsim-field.json`.

## GamePieceArenaPhysicsSim

Moves many balls with simple physics. Balls bounce off the floor, walls, each other and robots.

* **`new GamePieceArenaPhysicsSim()`**: Uses the default settings.
* **`new GamePieceArenaPhysicsSim(config)`**: Uses your own settings.
* **`addStaticObstacle(rect)`**: Adds a solid block.
* **`spawnFloorPiece(pos)`**: Puts a ball on the floor.
* **`spawnPiece(x, y, z, vx, vy, vz)`**: Adds a moving ball.
* **`launchParabolicArc(launchPos, launchHeightMeters, landingPos)`**: Throws a ball toward a point. Air drag makes it land a little short.
* **`enqueueChuteReturn(nowSec, exitPositionMeters, exitVelocityMps)`**: Brings a scored ball back after a delay.
* **`releaseReadyChuteReturns(nowSec)`**: Releases the balls whose delay is over. It returns how many.
* **`consumeInIntakeFootprint(robotPose, footprint, maxCount)`**: Removes balls inside the intake area. It returns how many.
* **`step(dtSec, robots)`**: Moves everything forward in time.

**Getters:** `getPiecePoses()`, `getActivePieceCount()`, `getQueuedChuteCount()`, `getBounceCount()`, `getBallCollisionCount()`, `getRobotBumpCount()`, `getChuteReturnsReleased()`, `getConfig()`.

### ObstacleRect

* **`minX`**, **`minY`**, **`maxX`**, **`maxY`**: The area.
* **`maxZ`**: The top. Balls above it fly over.

### RobotBodyState

One robot that can push balls.

* **`xMeters`**, **`yMeters`**, **`headingRad`**: Its position and direction.
* **`vxMps`**, **`vyMps`**: Its speed on the field.
* **`radiusMeters`**: Its size as a circle.
* **`frontIntakeDeployed`**: `true` while the intake is out.

## ArenaGamePiecePhysicsConfig

Get one from `defaults()`. To change values, use `builder()` or `toBuilder()`, then call `build()`. Each builder method has the same name as the value it sets.

* **`radiusMeters`**: Ball radius. Default 0.075.
* **`gravityMps2`**: Gravity. Default 9.81.
* **`floorRestitution`**: Bounce on the floor, 0 to 1. Default 0.56.
* **`wallRestitution`**: Bounce on walls. Default 0.60.
* **`ballRestitution`**: Bounce between balls. Default 0.55.
* **`rollingFrictionMps2`**: How fast a rolling ball slows down. Default 0.95.
* **`airDragPerSec`**: Speed lost in air per second. Default 0.16.
* **`chuteDelaySec`**: Delay before a scored ball returns. Default 2.
* **`substepsPerTick`**: Calculation steps per call. Default 2.
* **`fieldLengthMeters`**, **`fieldWidthMeters`**: Field size. Default 16.54 by 8.21.
* **`fieldOrigin`**: Where positions start. Default [`CENTER_RED`](#fieldorigin).

**Constants:** `DEFAULT_RADIUS_METERS`, `DEFAULT_GRAVITY_MPS2`, `DEFAULT_FLOOR_RESTITUTION`, `DEFAULT_WALL_RESTITUTION`, `DEFAULT_BALL_RESTITUTION`, `DEFAULT_ROLLING_FRICTION_MPS2`, `DEFAULT_AIR_DRAG_PER_SEC`, `DEFAULT_CHUTE_DELAY_SEC`, `DEFAULT_SUBSTEPS_PER_TICK`, `DEFAULT_FIELD_LENGTH_METERS`, `DEFAULT_FIELD_WIDTH_METERS`.

## IntakeFootprintConfig

The area in front of the robot where the intake picks up balls. Use `defaults()`, `builder()` or `toBuilder()`, and end with `build()`.

* **`minLocalXMeters`**: Where the area starts, from the robot center. Default 0.18.
* **`maxLocalXMeters`**: Where it ends. Default 0.82.
* **`halfWidthYMeters`**: Half of its width. Default 0.45.
* **`maxIntakeZMeters`**: Highest ball it can take. Default 0.28.
* **`maxPiecesPerTick`**: Most balls per call. Default 3.

**Constants:** `DEFAULT_MIN_LOCAL_X_METERS`, `DEFAULT_MAX_LOCAL_X_METERS`, `DEFAULT_HALF_WIDTH_Y_METERS`, `DEFAULT_MAX_INTAKE_Z_METERS`, `DEFAULT_MAX_PIECES_PER_TICK`.

## RobotBoundaryConfig

Keeps robots inside the walls and apart from each other. Use `defaults()`, `builder()` or `toBuilder()`, and end with `build()`.

* **`bumperLengthMeters`**, **`bumperWidthMeters`**: Robot size with bumpers. Default 0.8382 by 0.8636.
* **`wallPaddingMeters`**: Gap to the wall. Default 0.015.
* **`minRobotSpacingMeters`**: Smallest distance between two robot centers. Default 0.90.
* **`fieldLengthMeters`**, **`fieldWidthMeters`**: Field size. Default 16.54 by 8.21.
* **`fieldOrigin`**: Where positions start. Default [`CENTER_RED`](#fieldorigin).

**Methods**

* **`clampInsideWalls(position, headingRad, frontExtensionMeters)`**: Moves a robot back inside the walls.
* **`resolveMultiRobotSpacing(xs, ys, iterations)`**: Pushes robots apart. It changes the two arrays.

**Constants:** `DEFAULT_BUMPER_LENGTH_METERS`, `DEFAULT_BUMPER_WIDTH_METERS`, `DEFAULT_WALL_PADDING_METERS`, `DEFAULT_MIN_ROBOT_SPACING_METERS`, `DEFAULT_FIELD_LENGTH_METERS`, `DEFAULT_FIELD_WIDTH_METERS`.

## CorridorShuttlePlanner

* **`launchToNearestCorridor(arenaSim, launchPos, launchZ, corridors, fracX, fracY)`**: Throws a ball into the closest landing area. It returns the landing point. `fracX` and `fracY` pick the spot inside the area, from 0 to 1.

### CorridorLandingZone

* **`minX`**, **`maxX`**, **`minY`**, **`maxY`**: The landing area.

**Methods:** `center()` returns the middle. `sample(fracX, fracY)` returns a point inside.
