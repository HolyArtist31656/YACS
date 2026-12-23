---
description: Publish poses to AdvantageScope and create its robot folder.
icon: display
---

# yacsim.core.advantagescope

`CadRobotSimulator` uses these classes for you. You need them only for a custom setup. The published topics are listed in [File formats and topics](../../documentation/reference/manifest-and-physics-reference.md).

* [`AdvantageScopeConfigGenerator`](#advantagescopeconfiggenerator): Creates the robot folder for AdvantageScope.
* [`AdvantageScopePublisher`](#advantagescopepublisher): Publishes poses and collisions.
* [`CadCameraConfig`](#cadcameraconfig): Describes one camera.
* [`AdvantageScopeComponentBridge`](#advantagescopecomponentbridge): Helps with a robot folder you made by hand.
* [`AdvantageScopeTrajectoryBridge`](#advantagescopetrajectorybridge): Turns path points into poses.

## AdvantageScopeConfigGenerator

Creates a `Robot_<name>` folder with a `config.json` file and the `.glb` models. Three methods have an overload with `chassisGroundOffsetZ`, which moves the chassis up or down in meters.

* **`installToAdvantageScope(robotConfig)`**: Writes the folder where AdvantageScope looks for it.
* **`exportAssetBundle(robotConfig, parentAssetsDir)`**: Writes the folder where you want it.
* **`buildConfigJson(robotConfig)`**: Returns the text of `config.json`.
* **`exportStarterLayout(robotConfig, outputFile)`**: Writes an AdvantageScope layout file with the YACS topics.
* **`buildStarterLayoutJson(robotConfig)`**: Returns the text of that layout.
* **`resolveDefaultUserAssetsDir()`**: Returns the folder AdvantageScope uses on this computer.

## AdvantageScopePublisher

Publishes robot poses, part poses and collisions to NetworkTables. It can also write them to the robot log.

* **`new AdvantageScopePublisher(rootTableName)`**: Opens the topics below this table.
* **`new AdvantageScopePublisher(rootTableName, rollers)`**: Also opens speed topics for each roller.
* **`new AdvantageScopePublisher(rootTableName, rollers, enableDataLog, publishSimTruthPose)`**: Also chooses the log and the exact simulation pose.
* **`publish(robotPose, robotPose3d, componentPoses, collisions)`**: Publishes one set of values.
* **`publish(robotPose, robotPose3d, componentPoses, collisions, rollerRadPerSec)`**: Adds roller speeds in radians per second.
* **`publish(robotPose, robotPose3d, simTruthPose3d, componentPoses, collisions, rollerRadPerSec)`**: Adds the exact simulation pose.
* **`close()`**: Closes every topic.

## CadCameraConfig

One camera for the AdvantageScope 3D view. This does not simulate AprilTags. Use YALL for that.

* **`name`**: The name shown in AdvantageScope.
* **`robotToCamera`**: Where the camera sits on the robot.
* **`fovDegrees`**: How wide the camera sees, in degrees.
* **`resolutionWidthPx`**: Image width in pixels.
* **`resolutionHeightPx`**: Image height in pixels.

## AdvantageScopeComponentBridge

* **`buildComponentPoses(expectedComponentCount, poses)`**: Returns an array with exactly this many poses.
* **`restingPoseFromZeroed(zeroedX, zeroedY, zeroedZ, zeroedPitchDeg)`**: Returns the pose that undoes a part's zero position in `config.json`.

## AdvantageScopeTrajectoryBridge

* **`toTrajectoryPoses(waypoints, zHeightMeters)`**: Turns 2D points into poses at one height, so AdvantageScope can draw them.
