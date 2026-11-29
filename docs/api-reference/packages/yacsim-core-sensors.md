# `yacsim.core.sensors`

Public API types in `yacsim.core.sensors` (4 types).

## `FrictionCircleSlipModel` (`class`)

Friction-circle swerve traction and wheel-slip model clamping total carpet traction force to `mu * m * g` (equivalently `mu * m * g / 4` per module). When commanded acceleration exceeds carpet grip, wheel-encoder odometry advances faster than true chassis...

**Key constructors and methods:**

- `FrictionCircleSlipModel(SensorFaultConfig config, Pose2d initialPose)`
- `SlipStepResult step( double dtSeconds, double commandedVxFieldMps, double commandedVyFieldMps, double omegaRadPerSec)`

## `Lidar3dSim` (`class`)

360-degree 3D LiDAR cluster simulator (Unitree 4D LiDAR L2 at 5.55 Hz or Livox Mid-360 at 10 Hz) with self-chassis footprint masking, ±2 cm Gaussian range noise, and line-of-sight occlusion against static `FieldObstacle3d` OBBs loaded from `yacsim-field.json`.

**Key constructors and methods:**

- `Lidar3dSim(SensorFaultConfig config, List<FieldObstacle3d> staticObstacles)`
- `Optional<List<LidarCluster>> scan( double timestampSec, Pose3d egoTruthPose3d, List<Translation3d> dynamicTargetsField)`

## `QuestNavSim` (`class`)

Deterministic 120 Hz wired Meta Quest 3 / 3S VIO simulator (`QuestNav`) driven by YACSim's ground-truth `SimTruthPose3d`. Models bounded random-walk drift, 5-10 ms wired USB-C Ethernet transport latency, tracking-loss blackouts, and Phase 1 / Phase 2...

**Key constructors and methods:**

- `QuestNavSim(SensorFaultConfig config)`
- `void injectTrackingLoss(double currentTimestampSec, double durationSec)`
- `void resetPose(Pose3d alignedFieldPose)`
- `Optional<VioSample> step(double timestampSec, Pose3d truthPose3d)`
- `double getCurrentDriftMeters()`

## `SensorFaultConfig` (`record`)

Deterministic noise, latency, dropout, and traction-slip configuration for non-camera 3D environment and chassis physics simulation models in `yacsim.core.sensors`. Camera and AprilTag simulation is intentionally excluded from YACSim and owned by YALL...

**Key constructors and methods:**

- `SensorFaultConfig ideal()`
- `SensorFaultConfig realistic2027()`
- `SensorFaultConfig stressFaults()`
