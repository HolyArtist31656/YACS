---
description: Simulate balls in flight, pick shots and fit drag to real data.
icon: basketball
---

# yacsim.core.ballistics

A guide with examples is [How do I simulate a shot?](../../documentation/how-to/simulate-3d-ballistics-and-tune-drag.md) The physics is explained in [How a game piece flies](../../documentation/understanding/rk4-ballistics-and-aerodynamics.md).

* [`ProjectileSpec`](#projectilespec): Mass, size and drag of a game piece.
* [`ProjectilePhysicsSim`](#projectilephysicssim): Flies game pieces through the air.
* [`ProjectileState`](#projectilestate): One game piece in flight.
* [`FieldObstacle3d`](#fieldobstacle3d): A solid box or a target.
* [`AerodynamicCorrectionConfig`](#aerodynamiccorrectionconfig): Small extra air effects.
* [`BallisticCalibrationFitter`](#ballisticcalibrationfitter): Finds the drag from measured shots.
* [`RobustShotSelector`](#robustshotselector): Picks the shot that forgives small errors.
* [`ConstantRpmKickerTrimModel`](#constantrpmkickertrimmodel): Aims with the hood at one wheel speed.
* [`TrajectoryArcPublisher`](#trajectoryarcpublisher): Draws arcs in AdvantageScope.
* [`TrajectoryArcDeltaFilter`](#trajectoryarcdeltafilter): Skips arcs that barely changed.

## ProjectileSpec

A record that describes one game piece.

* **`name`**: Any name.
* **`massKg`**: Mass in kilograms.
* **`radiusMeters`**: Radius in meters.
* **`dragCoefficient`**: How strongly air slows it down. A smooth ball is about 0.47.
* **`airDensityKgPerM3`**: Air density. Sea level is 1.225.
* **`magnusLiftCoefficient`**: How strongly spin lifts it.
* **`gravityMps2`**: Gravity in m/s/s.
* **`restitution`**: Bounce from 0 (none) to 1 (full).

**Presets**

* **`frcFuel2026()`**: 0.22 kg, 0.075 m radius, drag 0.47, spin lift 0.15.
* **`frcNote2024()`**: 0.235 kg, 0.178 m radius, drag 0.55, spin lift 0.05.
* **`frcCoral2025()`**: 0.65 kg, 0.057 m radius, drag 0.82, no spin lift.
* **`vacuum(name, massKg, radiusMeters)`**: No air. Use it to compare with textbook equations.

The preset drag values are starting points. Measure your own shots to improve them.

**Also here:** `crossSectionAreaM2()`, `STANDARD_AIR_DENSITY_KG_PER_M3` (1.225) and `STANDARD_GRAVITY_MPS2` (9.80665).

## ProjectilePhysicsSim

Flies many game pieces at once. Positions are field positions in meters.

* **`new ProjectilePhysicsSim()`**: Creates an empty simulation.
* **`withAerodynamicCorrections(config)`**: Adds small air effects. Off by default.
* **`addObstacle(obstacle)`**: Adds a solid box or a target.
* **`addObstacles(list)`**: Adds many, for example from a field file.
* **`withMaxActiveProjectiles(maxActive)`**: How many pieces to keep. Default 32.
* **`withMaxLifetimeSeconds(maxLifetimeSeconds)`**: When to remove a piece that still flies. Default 6 s.
* **`launch(spec, launchPositionMeters, initialVelocityMps, spinRadPerSec)`**: Fires one piece.
* **`step(dtSeconds)`**: Moves every piece forward in time.
* **`predictArc(spec, launchPositionMeters, initialVelocityMps, spinRadPerSec, dtSeconds, maxSteps)`**: Returns the path without firing.
* **`simulateToLanding(spec, launchPositionMeters, initialVelocityMps, spinRadPerSec, targetHeightMeters, dtSeconds, maxSeconds)`**: Finds where the falling piece crosses a height. The result is empty if it never does.
* **`clearProjectiles()`**: Removes every piece and resets the score.

**Getters:** `getProjectiles()`, `getActiveProjectilePoses()`, `getScoredCount()`, `getAerodynamicCorrections()`.

### LandingObservation

The result of `simulateToLanding`.

* **`landingPositionMeters`**: Where it crossed the height.
* **`horizontalRangeMeters`**: Distance from the launch point.
* **`timeOfFlightSeconds`**: Flight time.
* **`entryAngleRad`**: How steeply it came down, in radians.
* **`impactSpeedMps`**: Speed at that point.

## ProjectileState

One game piece at one moment. `toPose3d()` returns its pose for AdvantageScope.

* **`id`**: A number that is different for every piece.
* **`spec`**: Its `ProjectileSpec`.
* **`positionMeters`**, **`velocityMps`**, **`spinRadPerSec`**: Its motion on the field.
* **`ageSeconds`**: Time since launch.
* **`active`**: `true` while it flies.
* **`scored`**: `true` after it hit a target.
* **`hitObstacleName`**: What it hit, if anything.

## FieldObstacle3d

A box on the field.

* **`name`**: Any name.
* **`localBounds`**: The size of the box.
* **`pose`**: Where the box is on the field.
* **`scoringTarget`**: `true` if a hit counts as a score.

**Create one**

* **`axisAlignedObstacle(name, fieldBounds)`**: A solid box.
* **`axisAlignedTarget(name, fieldBounds)`**: A box that counts as a score.
* **`loadFieldManifest(fieldJsonPath)`**: Reads every box in a `yacsim-field.json` file.

## AerodynamicCorrectionConfig

Small effects for a light, hollow ball. For Fuel they change the range by about 0.7 to 2%.

* **`buoyancyEnabled`**: Air pushes the ball up a little.
* **`addedMassCoefficient`**: The ball drags some air along. Use 0.5 for a ball or 0 to turn it off.
* **`spinDecayRatePerSec`**: How fast the spin fades.
* **`maxInternalSubstepSeconds`**: Longest calculation step. Use 0 to keep your own step.

**Methods**

* **`disabled()`**: Everything off. This is the default.
* **`frcFuelHighFidelity()`**: Buoyancy on, added mass 0.5, spin decay 0.35 per second, 1 ms steps.
* **`withSpinDecayRatePerSec(newSpinDecayRatePerSec)`**: A copy with another spin decay.
* **`displacedVolumeM3(spec)`**: Volume of the ball.
* **`effectiveMassKg(spec)`**: Mass including the dragged air.
* **`buoyancyForceNewtons(spec)`**: Upward push of the air.

## BallisticCalibrationFitter

* **`fit(baseline, baseAero, launchHeightMeters, targetHeightMeters, shots, validationFraction, seed)`**: Finds drag, spin lift and spin decay that match your shots. Give it at least 2 shots and a `validationFraction` from 0 to 0.5. How many shots to measure is in [How do I match the ball simulation to real shots?](../../documentation/how-to/calibrate-ballistics-and-replay-wpilog.md)

### CalibrationShot

One measured shot.

* **`launchSpeedMps`**: Launch speed in m/s.
* **`hoodPitchRad`**: Launch angle above horizontal, in radians.
* **`backspinRadPerSec`**: Backspin. Positive lifts the ball.
* **`measuredRangeMeters`**: Measured distance.
* **`measuredEntryAngleRad`**: Measured angle on the way down.
* **`weight`**: How much this shot counts. Normally 1.

### CalibrationResult

* **`fittedSpec`**, **`fittedAero`**: The values to use from now on.
* **`trainRangeRmseMeters`**, **`trainEntryAngleRmseDeg`**: Typical error on the shots used for the fit.
* **`validationRangeRmseMeters`**, **`validationEntryAngleRmseDeg`**: Typical error on the shots kept aside.
* **`trainCount`**, **`validationCount`**: How many shots are in each group.

## RobustShotSelector

* **`selectMostRobust(spec, aero, launchHeightMeters, targetHeightMeters, targetRangeMeters, sigmaSpeedMps, sigmaPitchRad, candidates)`**: Tests each candidate. It returns the one that stays closest to the target when speed and angle are slightly wrong. The two `sigma` values are your robot's typical errors.

### ShotCandidate

* **`launchSpeedMps`**, **`hoodPitchRad`**, **`backspinRadPerSec`**: One possible shot.

### EvaluatedShot

* **`candidate`**: The chosen shot.
* **`predictedRangeMeters`**, **`entryAngleRad`**: Where and how it lands.
* **`speedSensitivityMetersPerMps`**: How far the landing point moves per 1 m/s of speed error.
* **`pitchSensitivityMetersPerRad`**: How far it moves per radian of angle error.
* **`robustnessCost`**: The combined score. Lower is better.

## ConstantRpmKickerTrimModel

For a shooter whose wheel keeps one speed. The hood angle sets the distance.

* **`new ConstantRpmKickerTrimModel(nominalFlywheelSpeedMps, minHoodPitchRad, maxHoodPitchRad)`**: Sets the ball speed and the hood limits.
* **`compute(desiredHorizontalSpeedMps, desiredBackspinRadPerSec)`**: Returns the hood angle for a horizontal speed.
* **`setEventExitVelocityTrim(scale)`**: Corrects the ball speed at an event. Values stay between `MIN_TRIM_SCALE` (0.80) and `MAX_TRIM_SCALE` (1.20).
* **`getEventExitVelocityTrim()`**: Returns the current correction.

### LaunchOutput

* **`effectiveExitSpeedMps`**: Ball speed after the correction.
* **`hoodPitchRad`**: Hood angle in radians.
* **`backspinRadPerSec`**: The backspin you asked for.

## TrajectoryArcPublisher

Publishes arcs and flying pieces below `/<table>/Ballistics/`. It publishes only when something changed.

* **`new TrajectoryArcPublisher(rootTableName)`**: Uses NetworkTables.
* **`new TrajectoryArcPublisher(rootTableName, enableDataLog)`**: Can also write to the robot log.
* **`new TrajectoryArcPublisher(rootTableName, enableNetworkTables, enableDataLog)`**: Chooses both.
* **`publishPredictedArc(arcPoses)`**: Publishes the result of `predictArc`.
* **`publishActiveProjectiles(sim)`**: Publishes every piece in flight.
* **`close()`**: Closes the topics.

**Getters:** `getPublishedArcFrames()`, `getPublishedProjectileFrames()`.

## TrajectoryArcDeltaFilter

Decides if an arc is worth publishing again. It also limits the number of points. It does not publish anything itself, and `TrajectoryArcPublisher` does not use it for you.

* **`new TrajectoryArcDeltaFilter(epsilonMeters, maxVertices)`**: Sets the smallest move that counts, in meters, and the largest number of points (at least 2).
* **`filter(polyline)`**: Returns the points to publish. The result is empty if you should publish nothing.
* **`reset()`**: Accepts the next valid arc, even if it did not change.

The filter compares the start, the middle and the end with the last arc it accepted. It does not see a change that leaves all three in place. An arc with a value that is not a real number is rejected.

An arc without points is accepted once, as an array of length 0. Publish it to clear the old arc.

**Getters:** `getAcceptedFrames()`, `getSuppressedFrames()`, `getRejectedFrames()`.
