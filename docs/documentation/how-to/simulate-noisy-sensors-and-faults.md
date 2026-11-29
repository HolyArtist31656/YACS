# How do I simulate noisy QuestNav VIO, 3D LiDAR, and friction-circle wheel slip?

Use this guide to decouple noisy simulated odometry from ground-truth poses so you can test localization and sensor recovery before touching real hardware.

## Before you start

This guide assumes `YACSim-core` is installed (see [Install YACS](../tutorials/install-yacs.md)). Remember YACS's YASS library boundary: camera and AprilTag simulation lives in `YALL` (`yall.sim.VisionSim`), while `yacsim.core.sensors` owns non-camera 3D environment and chassis physics sensors.

## Wire noisy sensors and wheel slip

{% stepper %}
{% step %}
### Configure realistic 2027 sensor faults with `SensorFaultConfig`

`SensorFaultConfig.realistic2027()` provides repeatable latency, Gaussian noise, random-walk drift, and dropout probabilities for headless fault-injection tests.

```java
// Fragment: create a realistic fault config (package first.robot.sim)
import yacsim.core.sensors.SensorFaultConfig;

SensorFaultConfig faults = SensorFaultConfig.realistic2027();
```

**Check it:** Confirm `faults` constructs cleanly with finite positive standard deviations and non-negative dropout probabilities.
{% endstep %}

{% step %}
### Simulate QuestNav 120 Hz VIO drift and 3D LiDAR raycasts

`QuestNavSim` adds bounded random-walk drift, 5 to 10 ms latency, and tracking-loss flags on top of your ground-truth robot pose. `Lidar3dSim` raycasts against `FieldObstacle3d` geometry with configurable Gaussian range noise.

```java
// Fragment: step QuestNavSim and Lidar3dSim from ground-truth pose
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import yacsim.core.ballistics.FieldObstacle3d;
import yacsim.core.sensors.Lidar3dSim;
import yacsim.core.sensors.QuestNavSim;
import yacsim.core.sensors.SensorFaultConfig;

QuestNavSim questSim = new QuestNavSim(SensorFaultConfig.realistic2027(), 2027L);
Lidar3dSim lidarSim = new Lidar3dSim(SensorFaultConfig.realistic2027(), 2027L);

Pose3d truthPose = new Pose3d();
var questSample = questSim.sample(truthPose, 0.02);
var lidarHits = lidarSim.scan(truthPose, List.<FieldObstacle3d>of(), 0.02);
```

**Check it:** Verify `questSample` tracks close to `truthPose` when tracking is active, and diverges smoothly when you inject a blackout or high drift.
{% endstep %}

{% step %}
### Decouple wheel odometry from ground truth with `FrictionCircleSlipModel`

`FrictionCircleSlipModel` clamps commanded chassis acceleration to the circular carpet friction limit (`mu * g`) and integrates truth vs. odometry displacement with trapezoidal integration so wheel slip causes realistic odometry drift.

```java
// Fragment: step friction-circle wheel slip in simulationPeriodic()
import yacsim.core.sensors.FrictionCircleSlipModel;

FrictionCircleSlipModel slipModel = new FrictionCircleSlipModel(1.1, 0.02);
var step = slipModel.step(0.02, 4.5, 0.0, 0.0);
```

**Check it:** Compare `step.truthPose2d()` against `step.odometryPose2d()` under a high-acceleration command above `mu * g`. Confirm the two poses diverge under slip and stay matched under gentle acceleration.
{% endstep %}
{% endstepper %}

## If it did not work

- **Simulated camera AprilTags are missing:** YACS intentionally delegates AprilTag camera simulation to `YALL` (`yall.sim.VisionSim` + `CameraModel`). Combine `YALL` for cameras with `yacsim.core.sensors` for QuestNav, LiDAR, and wheel slip.
- **Simulation results vary between CI runs:** Always pass a fixed seed (`2027L`) into `QuestNavSim` and `Lidar3dSim` so JUnit 5 replay tests stay bit-exact.
