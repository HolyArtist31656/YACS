# Changelog

## Unreleased
- The Onshape exporter counts each part for one link only, so the chassis and links add up to the robot mass. Before, a link included the links it carried and the chassis had the mass of the whole robot. Code that used `getLinkMass` or `getJointMomentOfInertia` for a loaded joint now has to add the carried links.
- `CadMassProperties` and `CadManifestLoader` keep all six inertia tensor components (`ixx`, `iyy`, `izz`, `ixy`, `ixz`, `iyz`) from JSON and URDF. The six-argument constructor still works and sets the products of inertia to zero.
- Added a prototype MJCF exporter (`tools/onshape-exporter/mjcf_exporter.py`) that splits concave hoppers, hoods, and chutes into capped convex collision hulls and stops if a hull blocks the channel.
- `yacsim_onshape_exporter.py --emit-mjcf` writes the robot as MJCF for the YAPS `RobotModel`. Mate connectors named `roller_*`, `belt_*`, `beambreak_*`, `colorsensor_*`, `canrange_*`, `closing_*`, `piston_*`, and `channel_*` become motors, belts, sensors, loop closures, and paths.

## v2027.6.6-alpha8 (2026-11-29)
- Added SimulatedRobotFaultModel, CadPhysicalSpecExtractor (Wave 1), and MatchDegradationSimModel (Wave 2) for online RLS and disabled-robot simulation testing.
- Resolved Nov 29 8-repo line audit defects (A29-02) and added fault and match degradation GitBook how-to documentation.

## v2027.6.6-alpha7 (2026-11-28)
- Added `YacsimWpilogReplayGateTest` verifying binary `.wpilog` replay via pure-Java WPILib `DataLogReader` with strict timestamp monotonicity and `0.0 m` golden `RobustShotSelector` parity.
- Added root `AGENTS.md` + `CLAUDE.md`, full 11-package GitBook API reference (`docs/api-reference/packages/`), and three new how-to guides (noisy sensors, ballistics calibration/replay, and YAMS 2027 mechanism bridging).

## v2027.6.6-alpha6 (2026-11-28)
- Added `YacsimDeterminismAndReplayTest` verifying bit-exact `0.0 m` delta repeatability for `RobustShotSelector` and 500-trial monotonic/clamped bounds for `ConstantRpmKickerTrimModel`.

## v2027.6.6-alpha5 (2026-11-28)
- Added `RobustShotSelector` for perturbation-sensitivity shot ranking across range, speed, and wind errors.
- Added `ConstantRpmKickerTrimModel` for fixed-RPM flywheel shooting with clamped hood pitch and kicker velocity trim.
- Added `YacsEliteBallisticsFeaturesTest` and GitBook how-to documentation.

## v2027.6.6-alpha4 (2026-11-28)
- Fixed NWU pitch/roll slope-gravity signs in `DynamicWeightTransferModel`, mid-stage RK4 spin decay + zero-alloc scratch buffers in `ProjectilePhysicsSim`, holdout `Double.NaN` validation RMSE in `BallisticCalibrationFitter`, and trapezoidal displacement in `FrictionCircleSlipModel`.
- Added `MathPhysicsAuditHardeningTest`.

## v2027.6.6-alpha1 (2026-11-27)
- Added `DynamicWeightTransferModel`, `TireSlipCurveModel`, `TerrainBumpHeightmap`, `PathTrajectoryValidator`, `CadCameraExtractionTest`, and `Yams2027SpiBridgeTest` on WPILib `2027.0.0-alpha-8` and Java 25.
