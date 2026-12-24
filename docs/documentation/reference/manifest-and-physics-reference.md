---
description: Every field of yacsim-robot.json and yacsim-field.json, and the published topics.
icon: table
---

# File formats and topics

## yacsim-robot.json

The manifest describes one robot. `CadManifestLoader.loadJson(...)` and `CadRobotConfig.fromManifest(...)` read it. YACS ignores fields that it does not know.

Lengths are in meters, angles in radians, and masses in kilograms, unless the name says something else. X points forward, Y points left, and Z points up. The origin is on the floor in the middle of the robot.

[Load a robot from CAD files](../tutorials/first-cad-sim/step-1-export-cad-or-urdf.md#describe-the-robot) shows a short example.

### Robot

* **`robotName`**: Name of the robot. Required.
* **`schemaVersion`**: Version of the format. Default `"1.0"`.
* **`sourceUrl`**: Address of the CAD file. Only for information.
* **`extensionXyMarginMeters`**: How far the robot may reach outside its frame.
* **`extensionMaxHeightMeters`**: How high it may reach. The limits work only when both are set.
* **`ignoreRestingOverlaps`**: `true` ignores parts that already touch at the start. Default `false`.
* **`autoGroundChassis`**: `true` lifts the chassis so that it stands on the floor. Default `false`.
* **`disableAdvantageScopeSimplification`**: `true` keeps every detail of the meshes in AdvantageScope. Default `false`.
* **`chassis`**: One [link](#link) that does not move.
* **`links`**, **`joints`**, **`cameras`**: Lists of the parts below.

### Link

* **`name`**: Name of the part. Required.
* **`meshFile`**: Mesh next to the manifest: `.glb`, `.gltf`, `.stl` or `.obj`. YACS skips links without a mesh.
* **`unitScaleToMeters`**: Factor from mesh units to meters. Default `1.0`. Use `0.001` for millimeters.
* **`zeroedPosition`**: `[x, y, z]` that moves the mesh to the origin.
* **`zeroedRotations`**: List of turns such as `{ "axis": "x", "degrees": 90 }`, applied in this order.
* **`collisionEnabled`**: `false` leaves this part out of the collision check. Default `true`.
* **`massProperties`**: Mass of the part, with these fields:
  * **`massKilograms`**: Required.
  * **`centerOfMassMeters`**: `[x, y, z]`.
  * **`ixxKgM2`**, **`iyyKgM2`**, **`izzKgM2`**: Moments of inertia.
  * **`volumeCubicMeters`**: Volume of the material.

### Joint

* **`name`**: Name of the joint. Your code uses it. Required.
* **`type`**: `fixed`, `revolute` (turns between two limits), `prismatic` (slides) or `continuous` (spins). Required.
* **`parentLink`**: The part that carries this joint. Default `"Chassis"`.
* **`childLink`**: The part that moves. Default: the name of the joint.
* **`originMeters`**: `[x, y, z]` of the joint, measured from the parent.
* **`originRpyRadians`**: `[roll, pitch, yaw]` of the joint.
* **`axis`**: `"X"`, `"Y"` or `"Z"`. Required for every type but `fixed`.
* **`inverted`**: `true` turns the direction around. Default `false`.
* **`minLimit`**, **`maxLimit`**: Hard limits, in radians or meters.
* **`softMinLimit`**, **`softMaxLimit`**: Limits for your code.
* **`startingPosition`**: Where the joint starts.
* **`lengthMeters`**: Length of an arm.
* **`wheelRadiusMeters`**: Radius of a wheel, roller or drum.
* **`momentOfInertiaKgM2`**: Moment of inertia around the joint.
* **`zeroOffset`**: Fixed offset after the motion, with `translationMeters` and `rpyRadians`.

### Camera

* **`name`**: Name of the camera. Required.
* **`position`**: `[x, y, z]` of the lens.
* **`rpyRadians`**: `[roll, pitch, yaw]`. A negative pitch looks up.
* **`fovDegrees`**: Horizontal field of view. Default `70`.
* **`resolution`**: `[width, height]` in pixels. Default `[1280, 720]`.

### Names

YACS ignores case, spaces, `_` and `-` in names. `FrontIntake`, `front_intake` and `front-intake` are the same.

## yacsim-field.json

`FieldObstacle3d.loadFieldManifest(...)` reads this file for the ball simulation. At the top it says how positions are measured:

* **`fieldOrigin`**: `CENTER_RED` for the center of the field with X toward the blue wall, or `BLUE` for the blue corner. Without it, the file counts as `BLUE`. Any other value is an error.
* **`fieldLengthMeters`**, **`fieldWidthMeters`**: Field size. YACS needs it to convert between the two origins. Default 16.54 by 8.21.

The list `obstacles` has one entry per box, with these fields:

* **`name`**: Name of the obstacle.
* **`minMeters`**, **`maxMeters`**: Two corners `[x, y, z]` of the box. Without them, YACS skips the entry.
* **`scoringTarget`**: `true` for a goal. Default `false`.
* **`poseMeters`**, **`rpyRadians`**: Moves and turns the box.

[How do I build a field from CAD?](../how-to/export-a-field.md) creates it with a script.

## Published topics

`CadRobotSimulator` publishes these topics under `/YACSim/`. Change the name with `withTelemetryTable(...)`.

* **`RobotPose`**: Pose of the robot, flat on the field.
* **`RobotPose3d`**: The same with height, pitch and roll.
* **`SimTruthPose3d`**: The true pose. It exists only after `withSimTruthPoseSupplier(...)`.
* **`ComponentPoses`**: One pose for every moving part.
* **`CollisionActive`**: `true` during a collision.
* **`CollisionDetails`**: The names of the parts, and the overlap in meters.
* **`Rollers/<name>/VelocityRPM`**: Speed of a roller. Rollers come from `addRollerTelemetry(...)` or from `continuous` joints that are connected to a YAMS motor.
* **`Rollers/<name>/SurfaceSpeedMPS`**: Speed of its surface in m/s.
* **`Rollers/<name>/Spinning`**: `true` when it turns.

`TrajectoryArcPublisher` adds two more:

* **`Ballistics/PredictedArc`**: The path of the planned shot.
* **`Ballistics/ActiveProjectiles`**: All balls in the air.

`withDataLogEnabled(true)` also writes the topics to the WPILib log file.
