# Changelog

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
- Added `DynamicWeightTransferModel`, `TireSlipCurveModel`, `TerrainBumpHeightmap`, and `PathTrajectoryValidator` with 5 new JUnit 5 + seeded fuzz tests (96/96 tests passing).
- Added CAD camera coordinate extraction (`CadCameraExtractionTest`) and YAMS 2027 Commands v3 SPI pose bridge (`Yams2027SpiBridgeTest`).
- Synced all examples and vendordeps to WPILib `2027.0.0-alpha-8` and Java 25.
