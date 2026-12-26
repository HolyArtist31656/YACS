---
description: What changed in each YACS version.
icon: clock-rotate-left
---

# Changelog

The newest version is at the top. The **Not released yet** part is in the code on GitHub, but not in the vendordep.

## Not released yet

**Changed**

* **WPILib version**: YACS now needs WPILib `2027.1-1.0-beta`. The vendordep has the new key `wpilibVersion`, which alpha versions of WPILib do not know.
* **Field positions start at the center of the field, with X toward the blue wall**, as in WPILib 2027. This changes the walls in `GamePieceArenaPhysicsSim` and `RobotBoundaryConfig`, and the boxes from `FieldObstacle3d.loadFieldManifest(...)`. Before, they started at the blue corner. Old code still compiles, but its numbers are wrong until you [convert them or choose `FieldOrigin.BLUE`](../api-reference/packages/yacsim-core-physics.md#fieldorigin).
* **Field exporter**: `yacsim-field.json` also starts at the center and says so in `fieldOrigin`. Files without this key count as blue-corner files and are converted. `--field-origin BLUE` writes the old numbers.
* **Examples**: They use the new `TimedRobot` names, such as `simulationStart()`.

**Fixed**

* **YAMS ID**: The vendordep asked for a YAMS ID that does not exist, so a new project did not build. Versions up to `2027.6.6-alpha8` need [a small correction by hand](../documentation/tutorials/install-yacs.md#correct-the-yams-id).
* **Field width**: The default is 8.07 m, the width of the welded field. It was 8.21 m, which put each side wall 7 cm too far out. Field files without `fieldWidthMeters` are converted with it.
* **Poses that are not numbers**: `ObbCollisionDetector` reported an infinite overlap for a NaN pose, and called it inside the robot's envelope. Now such boxes do not touch, and are outside the envelope.
* **Score count**: `ProjectilePhysicsSim.getScoredCount()` forgot scored pieces once more than the allowed number had been launched.

**Added**

* **Balls on the floor**: `GamePieceArenaPhysicsSim` rolls and bounces many balls. Its settings are `ArenaGamePiecePhysicsConfig`, `RobotBoundaryConfig` and `IntakeFootprintConfig`.
* **Landing areas**: `CorridorShuttlePlanner` throws a ball into the closest area.
* **AdvantageScope helpers**: `AdvantageScopeComponentBridge` and `AdvantageScopeTrajectoryBridge`.
* **Mass checks**: `CadPhysicalSpecExtractor` can reject inertia values that no real object has.
* **YAPS field**: The field exporter also writes `yaps-field.json`.

**Documentation**

* Every page is rewritten in plain language, and every example is checked against the code.
* Wrong claims are corrected. Examples are the size of the small air effects, a tire preset that never existed, and the install steps.
* A check in CI finds broken links, missing pages and text that is not plain ASCII.

## 2027.6.6-alpha8

2026-11-29

* **Added**: `SimulatedRobotFaultModel` for a robot that loses power. `MatchDegradationSimModel` for a robot that gets slower. `CadPhysicalSpecExtractor` to add up the mass of all parts.
* **Fixed**: The best grip in `TireSlipCurveModel`, the spin decay in small steps of `ProjectilePhysicsSim`, and the sensitivity in `RobustShotSelector`.
* **Fixed**: `QuestNavSim` now handles values that are not real numbers.

## 2027.6.6-alpha7

2026-11-28

* **Added**: A test that reads a `.wpilog` file and expects exactly the same shot choice.
* **Documentation**: API pages for every package, and three new how-to guides.

## 2027.6.6-alpha6

2026-11-28

* **Added**: Tests that the shot choice repeats exactly, and that 500 random kicker values stay inside the limits.

## 2027.6.6-alpha5

2026-11-28

* **Added**: `RobustShotSelector` picks the shot that forgives small errors.
* **Added**: `ConstantRpmKickerTrimModel` aims with the hood while the wheel keeps one speed.

## 2027.6.6-alpha4

2026-11-28

* **Fixed**: `DynamicWeightTransferModel` pushed the weight to the wrong side on a slope.
* **Fixed**: Spin decay in `ProjectilePhysicsSim`, the validation error in `BallisticCalibrationFitter`, and the distance driven in `FrictionCircleSlipModel`.

## 2027.6.6-alpha3

2026-11-28

* **Documentation**: Easier wording on the GitBook pages.

## 2027.6.6-alpha2

2026-11-28

* **Documentation**: API pages in GitBook, and a corrected README and contributing guide.

## 2027.6.6-alpha1

2026-11-28

* **Changed**: YACS now uses WPILib `2027.0.0-alpha-8` and Java 25.
* **Added**: `DynamicWeightTransferModel`, `TireSlipCurveModel`, `TerrainBumpHeightmap` and `PathTrajectoryValidator`.
* **Added**: Camera positions from CAD, and poses straight from YAMS mechanisms.
* **Fixed**: The WPILib year in the vendordep. A camera without a valid field of view now gives an error.

## Older versions

They are on the [GitHub releases page](https://github.com/HolyArtist31656/YACS/releases).
