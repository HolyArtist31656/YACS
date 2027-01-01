---
description: What changed in each YACS version.
icon: clock-rotate-left
---

# Changelog

The newest version is at the top. The **Not released yet** part is in the code on GitHub, but not in the vendordep.

## Not released yet

**Fixed**

* **YAMS ID**: The vendordep asked for a YAMS ID that does not exist, so a new project did not build. Versions up to `2027.6.6-alpha8` need [a small correction by hand](../documentation/tutorials/troubleshooting.md#correct-the-yams-id).
* **Score count**: `ProjectilePhysicsSim.getScoredCount()` forgot scored pieces once more than the allowed number had been launched.

**Added**

* **Balls on the floor**: `GamePieceArenaPhysicsSim` rolls and bounces many balls. Its settings are `ArenaGamePiecePhysicsConfig`, `RobotBoundaryConfig` and `IntakeFootprintConfig`.
* **Landing areas**: `CorridorShuttlePlanner` throws a ball into the closest area.
* **AdvantageScope helpers**: `AdvantageScopeComponentBridge` and `AdvantageScopeTrajectoryBridge`.
* **Fewer arc updates**: `TrajectoryArcDeltaFilter` skips arcs that barely changed and limits their number of points.
* **Mass checks**: `CadPhysicalSpecExtractor` can reject inertia values that no real object has.
* **Mass property checks**: `CadMassPropertiesValidator` stops a part with a bad mass, a center of mass outside its box, or inertia values that no real object has.
* **YAPS field**: The field exporter also writes `yaps-field.json`.
<<<<<<< ours
<<<<<<< ours
<<<<<<< ours
* **Subassemblies**: The Onshape exporter reads mates and cameras at every subassembly depth.
* **Full inertia**: `CadMassProperties` and `CadManifestLoader` keep all six inertia values from JSON and URDF. The constructor with six arguments still works.
* **Robot for YAPS**: `yacsim_onshape_exporter.py --emit-mjcf` writes the robot as MJCF. Mate connectors with names such as `roller_`, `belt_` and `beambreak_` become motors, belts and sensors.
* **Collision hulls**: The prototype `mjcf_exporter.py` splits hollow parts, such as hoppers and chutes, so that game pieces fit through.

**Changed**

* **Mass of each link**: The Onshape exporter counts each part for one link only. Before, a link included the links it carried. If you use `getLinkMass` or `getJointMomentOfInertia` for a loaded joint, add the carried links.
* **Bumps and Towers in `yaps-field.json`**: The Bumps are `HDPE`. Both Towers are in the file, centered on AprilTags 31 and 15, which is 0.29 m beside the middle of the alliance wall.
=======
* **GLB check**: `GlbHeaderValidator` checks the header and size of a `.glb` file before you load it.
>>>>>>> theirs
=======
* **Robot checks**: `RobotConfigSanityValidator` finds bad masses, inertia and sizes, and repeated names.
>>>>>>> theirs
=======
* **Joint tree check**: `MechanismTreeCycleValidator` finds cycles, parts without a parent, a missing chassis and repeated joint names.
>>>>>>> theirs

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

* **GLB check**: `GlbHeaderValidator` checks the header and size of a `.glb` file before you load it.

* **Robot checks**: `RobotConfigSanityValidator` finds bad masses, inertia and sizes, and repeated names.

* **Joint tree check**: `MechanismTreeCycleValidator` finds cycles, parts without a parent, a missing chassis and repeated joint names.
