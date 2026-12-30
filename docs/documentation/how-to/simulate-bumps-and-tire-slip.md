---
description: Give the simulated floor cable protectors and ramps, and the tires limited grip.
icon: road
---

# How do I simulate bumps and tire grip?

A flat floor and perfect tires hide problems. YACS calculates how a bump tilts the robot, and how much force each wheel can really pass to the carpet.

{% stepper %}
{% step %}
### Describe the floor

Add every bump and ramp in field coordinates, from the center of the field with X toward the blue wall. All numbers are in meters:

```java
TerrainBumpHeightmap floor =
    new TerrainBumpHeightmap()
        .addCableProtector("cable", 3.0, -4.0, 3.4, 4.0, 0.04)
        .addRampX("ramp", 6.0, 2.0, 7.0, 4.0, 0.15);
```

The four numbers after the name are two corners: smallest X and Y, then largest X and Y. The last number is the height. A ramp rises along X, so toward the blue wall, and ends in a sharp edge.

**Check it:** `floor.heightAt(3.2, 0.0)` returns `0.04`, the top of the cable protector.

**If it does not work:** If you get `0.0`, the point is outside. Compare X and Y with the corners.
{% endstep %}

{% step %}
### Put the robot on it

`projectPoseToTerrain` takes the flat pose of your robot and returns the tilted one:

```java
ChassisTerrainSample sample = floor.projectPoseToTerrain(pose, 0.60, 0.60);
Pose3d tiltedPose = sample.pose3d();
```

The two numbers are the distances between the wheels: front to back, then left to right. Use `tiltedPose` as the gyro angle in your simulation, or show it in AdvantageScope.

**Check it:** Place the robot at X = 2.9 m, just before the cable protector. `sample.pitchRad()` is negative, because the front wheels are higher.

**If it does not work:** WPILib counts pitch positive when the nose points down. Do not change the sign.
{% endstep %}

{% step %}
### Limit the force of each wheel

First get the load on the wheel, then ask the tire model how much force it can hold:

```java
DynamicWeightTransferModel weight = new DynamicWeightTransferModel(0.60, 0.60);
TireSlipCurveModel tires = new TireSlipCurveModel(TreadPreset.NITRILE_CARPET);

CornerLoads loads =
    weight.compute(
        56.0, // robot mass in kg
        new Translation3d(0.0, 0.0, 0.25), // center of gravity
        3.0, // forward acceleration in m/s/s
        0.0, // acceleration to the left in m/s/s
        sample.pitchRad(),
        sample.rollRad());

double wantedForce = 200.0; // newtons
double slip = 0.12; // the wheel turns 12% faster than the floor moves
double realForce = tires.clampWheelForceNewtons(loads.frontLeftNewtons(), wantedForce, slip);
```

**Check it:** `realForce` is never larger than `wantedForce`. With `slip = 1.0`, a spinning wheel, it is smaller.

**If it does not work:** With a slip of `0.0` the force is always zero. A tire has to slip a little before it can push.
{% endstep %}
{% endstepper %}

## Tread presets

| Preset | Best grip | Sliding | Best slip |
| --- | --- | --- | --- |
| `NITRILE_CARPET` | 1.25 | 0.92 | 12% |
| `NEOPRENE_CARPET` | 1.15 | 0.85 | 14% |
| `COLSON_CARPET` | 1.00 | 0.76 | 15% |
| `WORN_TREAD_CARPET` | 0.82 | 0.62 | 16% |

These are typical values, not measurements of your wheels. Pull your robot with a scale to find its real grip, and use `new TireConfig(...)` for your own numbers.

[Weight transfer, tipping and tire grip](../understanding/weight-transfer-and-tire-slip.md) explains the models.
