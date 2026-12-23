---
description: Simulate a headset tracker, a lidar, wheel slip and robot faults.
icon: satellite-dish
---

# yacsim.core.sensors

These classes add realistic errors to perfect simulation values. They do not simulate cameras or AprilTags. Use YALL for that. Examples are in [How do I simulate sensors with errors?](../../documentation/how-to/simulate-noisy-sensors-and-faults.md) and [How do I simulate a robot that breaks down?](../../documentation/how-to/simulate-faults-and-match-degradation.md)

* [`SensorFaultConfig`](#sensorfaultconfig): How big the errors are.
* [`QuestNavSim`](#questnavsim): A VR headset that tracks the robot.
* [`Lidar3dSim`](#lidar3dsim): A laser scanner that finds objects.
* [`FrictionCircleSlipModel`](#frictioncircleslipmodel): Wheels that slide.
* [`SimulatedRobotFaultModel`](#simulatedrobotfaultmodel): A robot that loses power.
* [`MatchDegradationSimModel`](#matchdegradationsimmodel): A robot that gets slower.

## SensorFaultConfig

**Presets**

* **`ideal()`**: No sensor errors.
* **`realistic2027()`**: Typical errors.
* **`stressFaults()`**: Large errors and a slippery floor.

**Values**

The numbers in brackets are from `realistic2027()`.

* **`seed`**: Start value for random numbers. The same seed gives the same errors (2027).
* **`questNavLatencySec`**: Delay of the headset (0.007).
* **`questNavDriftMetersPerSec`**: How fast its position drifts (0.012).
* **`questNavMaxDriftMeters`**: Largest drift (0.35).
* **`lidarScanRateHz`**: Scans per second (5.55).
* **`lidarRangeNoiseStdDevMeters`**: Typical distance error (0.02).
* **`lidarSelfMaskRadiusMeters`**: Ignores objects this close to the robot center (0.48).
* **`lidarMaxRangeMeters`**: Farthest object it sees (16).
* **`frictionCoefficientMu`**: Tire grip (1.15).
* **`robotMassKg`**: Robot mass (61).

## QuestNavSim

* **`new QuestNavSim(config)`**: Uses a `SensorFaultConfig`.
* **`step(timestampSec, truthPose3d)`**: Give it the exact pose. It returns the pose the headset would report.
* **`injectTrackingLoss(currentTimestampSec, durationSec)`**: Makes it lose tracking for some time.
* **`resetPose(alignedFieldPose)`**: Removes the drift, like a pose reset on the robot.
* **`getCurrentDriftMeters()`**: How far off it is now.

### VioSample

* **`estimatedPose3d`**: The reported pose.
* **`captureTimestampSec`**: When it was measured.
* **`trackingValid`**: `false` while tracking is lost.

## Lidar3dSim

* **`new Lidar3dSim(config, staticObstacles)`**: Objects behind an obstacle are hidden.
* **`scan(timestampSec, egoTruthPose3d, dynamicTargetsField)`**: Returns the objects it sees. The result is empty if no new scan is ready.

### LidarCluster

* **`fieldCenterMeters`**: Where the object is on the field.
* **`rangeMeters`**: Its distance.
* **`confidence`**: How sure the sensor is. It drops with distance, down to 0.5.
* **`timestampSec`**: Time of the scan.

## FrictionCircleSlipModel

Limits the robot's acceleration to the tire grip. When the wheels slide, the wheel odometry is wrong.

* **`new FrictionCircleSlipModel(config, initialPose)`**: Sets the grip and the start.
* **`step(dtSeconds, commandedVxFieldMps, commandedVyFieldMps, omegaRadPerSec)`**: Moves the robot with the speed you asked for.

### SlipStepResult

* **`truthPose2d`**: Where the robot really is.
* **`wheelOdometryPose2d`**: Where the wheels say it is.
* **`truthVxMps`**, **`truthVyMps`**: Its real speed.
* **`skidRatio`**: How much it slides.
* **`slipping`**: `true` while it slides.

## SimulatedRobotFaultModel

* **`new SimulatedRobotFaultModel(initialPose, faultStartSec, recoverySec, coastDownDecelMps2)`**: Sets when power is lost, when it returns, and how fast the robot slows down.
* **`step(timestampSec, commandedVxMps, commandedVyMps, commandedOmegaRadPerSec)`**: Returns the new pose. During the fault it ignores your command and rolls to a stop.

**Getters:** `isFaultActive()`, `currentSpeedMps()`, `currentPose()`.

## MatchDegradationSimModel

A **cycle** is the time to pick up and score once.

* **`new MatchDegradationSimModel(baselineCycleSec, degradationStartSec, maxMultiplier, rampDurationSec)`**: Sets the normal cycle, when it gets slower and by how much.
* **`simulatedCycleTimeSeconds(matchTimeSec)`**: Returns the cycle time at this moment.
