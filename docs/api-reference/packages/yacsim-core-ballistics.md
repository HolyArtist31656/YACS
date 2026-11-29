# `yacsim.core.ballistics`

Public API types in `yacsim.core.ballistics` (9 types).

## `AerodynamicCorrectionConfig` (`record`)

Optional high-fidelity aerodynamic corrections for `ProjectilePhysicsSim` RK4 integration targeting lightweight hollow FRC projectiles (such as 2026 REBUILT foam Fuel). Models three second-order physical effects that contribute roughly 5% range and...

**Key constructors and methods:**

- `AerodynamicCorrectionConfig disabled()`
- `AerodynamicCorrectionConfig frcFuelHighFidelity()`
- `AerodynamicCorrectionConfig withSpinDecayRatePerSec(double newSpinDecayRatePerSec)`
- `double displacedVolumeM3(ProjectileSpec spec)`
- `double effectiveMassKg(ProjectileSpec spec)`
- `double buoyancyForceNewtons(ProjectileSpec spec)`

## `BallisticCalibrationFitter` (`class`)

Zero-dependency two-observable `(landingRangeMeters, entryAngleRad)` ballistic calibration utility for fitting aerodynamic drag (`Cd`), Magnus spin lift (`Cm`), and spin-decay rate (`lambda_spin`) from empirical shooter test shots. Implements a...

**Key constructors and methods:**

- `CalibrationResult fit( ProjectileSpec baseline, AerodynamicCorrectionConfig baseAero, double launchHeightMeters, doub...`

## `ConstantRpmKickerTrimModel` (`class`)

FRC 2056-inspired constant-RPM flywheel + variable kicker-spin / hood release-angle model with a single scalar per-event exit-velocity trim coefficient for worn or varied game pieces.

**Key constructors and methods:**

- `ConstantRpmKickerTrimModel( double nominalFlywheelSpeedMps, double minHoodPitchRad, double maxHoodPitchRad)`
- `void setEventExitVelocityTrim(double scale)`
- `double getEventExitVelocityTrim()`
- `LaunchOutput compute(double desiredHorizontalSpeedMps, double desiredBackspinRadPerSec)`

## `FieldObstacle3d` (`record`)

Static 3D oriented bounding box (OBB) representing a field obstacle (such as a Hub base, Reef, Truss, or Wall) or a 3D scoring target volume (such as a Hub opening or Speaker mouth).

**Key constructors and methods:**

- `FieldObstacle3d axisAlignedObstacle(String name, BoundingBox3d fieldBounds)`
- `FieldObstacle3d axisAlignedTarget(String name, BoundingBox3d fieldBounds)`
- `List<FieldObstacle3d> loadFieldManifest(Path fieldJsonPath)`

## `ProjectilePhysicsSim` (`class`)

Zero-dependency pure-Java 4th-order Runge-Kutta (RK4) 3D projectile physics simulator with gravity, quadratic aerodynamic drag, Magnus spin lift, optional buoyancy/added-mass/spin-decay corrections at `0.001 s` sub-steps, floor bounce/stop, and 3D OBB...

**Key constructors and methods:**

- `ProjectilePhysicsSim()`
- `ProjectilePhysicsSim withAerodynamicCorrections(AerodynamicCorrectionConfig config)`
- `AerodynamicCorrectionConfig getAerodynamicCorrections()`
- `ProjectilePhysicsSim addObstacle(FieldObstacle3d obstacle)`
- `ProjectilePhysicsSim addObstacles(List<FieldObstacle3d> list)`
- `ProjectilePhysicsSim withMaxActiveProjectiles(int maxActive)`
- `ProjectilePhysicsSim withMaxLifetimeSeconds(double maxLifetimeSeconds)`
- `ProjectileState launch( ProjectileSpec spec, Translation3d launchPositionMeters, Translation3d initialVelocityMps, Tr...`
- `void step(double dtSeconds)`
- `List<Pose3d> predictArc( ProjectileSpec spec, Translation3d launchPositionMeters, Translation3d initialVelocityMps, T...`
- `Optional<LandingObservation> simulateToLanding( ProjectileSpec spec, Translation3d launchPositionMeters, Translation3...`
- `List<ProjectileState> getProjectiles()`
- `Pose3d[] getActiveProjectilePoses()`
- `int getScoredCount()`
- `void clearProjectiles()`

## `ProjectileSpec` (`record`)

Physical specification of an FRC airborne game piece for RK4 3D ballistic simulation with gravity, quadratic aerodynamic drag, and Magnus spin lift.

**Key constructors and methods:**

- `double crossSectionAreaM2()`
- `ProjectileSpec frcFuel2026()`
- `ProjectileSpec frcNote2024()`
- `ProjectileSpec frcCoral2025()`
- `ProjectileSpec vacuum(String name, double massKg, double radiusMeters)`

## `ProjectileState` (`record`)

Immutable snapshot of one simulated 3D airborne projectile.

**Key constructors and methods:**

- `Pose3d toPose3d()`

## `RobustShotSelector` (`class`)

Orbit 1690 / HighTide 4414-inspired error-robustness shot selector. Evaluates candidate `(launchSpeedMps, hoodPitchRad, backspinRadPerSec)` shots via RK4 and ranks them by a combined cost of landing range error plus partial-derivative sensitivity to...

**Key constructors and methods:**

- `Optional<EvaluatedShot> selectMostRobust( ProjectileSpec spec, AerodynamicCorrectionConfig aero, double launchHeightM...`

## `TrajectoryArcPublisher` (`class`)

Publishes predicted aiming arcs and live airborne projectile poses as `Pose3d[]` struct arrays to NetworkTables 4 (and optionally directly to WPILib `DataLog`) for AdvantageScope 3D Field visualization. Uses delta/change-detection throttling so unchanged...

**Key constructors and methods:**

- `TrajectoryArcPublisher(String rootTableName)`
- `TrajectoryArcPublisher(String rootTableName, boolean enableDataLog)`
- `TrajectoryArcPublisher( String rootTableName, boolean enableNetworkTables, boolean enableDataLog)`
- `void publishPredictedArc(List<Pose3d> arcPoses)`
- `void publishActiveProjectiles(ProjectilePhysicsSim sim)`
- `int getPublishedArcFrames()`
- `int getPublishedProjectileFrames()`
- `void close()`
