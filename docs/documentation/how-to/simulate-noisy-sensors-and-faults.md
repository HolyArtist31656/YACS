---
description: Test your localization with a drifting headset, a noisy LiDAR and slipping wheels.
icon: satellite-dish
---

# How do I simulate sensors with errors?

In a simple simulation, every sensor is perfect. Real ones drift, lag and drop out. YACS has models for three of them. Each one takes the true position of the robot and returns what the sensor would report.

{% hint style="info" %}
Cameras and AprilTags are not part of YACS. Use `yall.sim.VisionSim` from [YALL](https://github.com/Yet-Another-Software-Suite) for them.
{% endhint %}

{% stepper %}
{% step %}
### Pick how bad the errors are

`SensorFaultConfig` holds all error sizes and the **seed**. The seed is the start value of the random numbers. The same seed gives the same errors in every run.

```java
SensorFaultConfig faults = SensorFaultConfig.realistic2027();
```

* **`ideal()`**: No drift, no noise and no delay.
* **`realistic2027()`**: 7 ms delay, slow drift, normal carpet.
* **`stressFaults()`**: More delay, more drift and slippery carpet.

**Check it:** `faults.frictionCoefficientMu()` returns `1.15`.

**If it does not work:** To change one value, call `new SensorFaultConfig(...)` with all ten numbers.
{% endstep %}

{% step %}
### Simulate a QuestNav headset

QuestNav uses a VR headset to find the position of the robot. It drifts slowly and can lose tracking.

```java
QuestNavSim quest = new QuestNavSim(faults);

Optional<VioSample> sample = quest.step(timeSeconds, truePose);
sample
    .filter(VioSample::trackingValid)
    .ifPresent(s -> addVisionPose(s.estimatedPose3d(), s.captureTimestampSec()));
```

`addVisionPose` stands for your own method that updates the pose estimator. Call `step` once per loop.

To simulate a blackout of one second, call `quest.injectTrackingLoss(timeSeconds, 1.0)`.

**Check it:** During the blackout, `trackingValid()` is `false`. Your robot keeps driving on odometry.

**If it does not work:** The first call returns an empty `Optional`. That is correct, because the headset has a delay.
{% endstep %}

{% step %}
### Simulate a LiDAR

A LiDAR measures distances with a laser. This model gets a list of things to find, such as other robots. It returns the ones that it can see.

```java
Lidar3dSim lidar =
    new Lidar3dSim(
        faults,
        List.of(
            FieldObstacle3d.axisAlignedObstacle(
                "wall", new BoundingBox3d(4.0, -1.0, 0.0, 4.2, 1.0, 2.0))));

Optional<List<LidarCluster>> clusters =
    lidar.scan(
        timeSeconds,
        truePose,
        List.of(new Translation3d(3.0, 0.0, 0.3), new Translation3d(6.0, 0.0, 0.3)));
```

Use the same field origin for the walls, the robot and the targets.

**Check it:** Put the robot at (0, 0). The scan finds the target at 3 m. The one at 6 m is missing, because the wall hides it.

**If it does not work:** Most calls return an empty `Optional`. The LiDAR scans only five or six times per second, so keep the last result.
{% endstep %}

{% step %}
### Simulate slipping wheels

When you speed up faster than the carpet allows, the wheels turn further than the robot moves:

```java
FrictionCircleSlipModel slip = new FrictionCircleSlipModel(faults, startPose);

SlipStepResult result = slip.step(0.02, fieldVx, fieldVy, omega);
Pose2d realPose = result.truthPose2d();
Pose2d odometryPose = result.wheelOdometryPose2d();
```

Pass the speeds you ask for: field-relative, in m/s and rad/s. The first number is the length of the loop in seconds.

**Check it:** Speed up to 4.5 m/s at 30 m/s/s and drive for one second. The odometry is then about 0.6 m ahead of the robot. At 4 m/s/s, the two stay within a few centimeters.

**If it does not work:** If the poses never separate, you accelerate too gently. With `realistic2027()`, wheels slip above about 11 m/s/s.
{% endstep %}
{% endstepper %}

Create each model once, and not in every loop. A new model starts again without drift.
