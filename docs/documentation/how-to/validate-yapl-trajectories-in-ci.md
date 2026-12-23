---
description: Test your real autonomous paths for tipping, sliding and steep floors.
icon: list-check
---

# How do I check my autonomous paths before a competition?

`PathTrajectoryValidator` checks a path from any tool: PathPlanner, BLine, Choreo or YAPL. It runs in a JUnit test. When someone changes a path so that the robot would tip, the test fails.

[Check an autonomous path](../tutorials/first-cad-sim/step-4-check-an-autonomous-path.md) shows a complete test with a simple path. This guide uses it for your own paths.

{% stepper %}
{% step %}
### Turn your path into waypoints

The validator needs a list of `TrajectoryWaypoint`: time in seconds, pose, and speed. Most path tools can give you a sample for every moment. Copy it like this:

```java
List<TrajectoryWaypoint> waypoints = new ArrayList<>();
for (double time = 0.0; time <= totalTimeSeconds; time += 0.02) {
  Pose2d pose = poseAt.apply(time);
  ChassisVelocities fieldSpeed = fieldSpeedAt.apply(time);
  waypoints.add(new TrajectoryWaypoint(time, pose, fieldSpeed));
}
```

`poseAt` and `fieldSpeedAt` stand for the functions of your path tool. The speed has to be **field-relative**. If your tool returns the speed as the robot sees it, turn it by the heading of the robot first.

**Check it:** `waypoints.size()` is about 50 for every second of the path.

**If it does not work:** Use a path without event markers first. Some tools need the whole robot program to load those.
{% endstep %}

{% step %}
### Describe your robot and the floor

```java
PathTrajectoryValidator validator =
    new PathTrajectoryValidator(
        new DynamicWeightTransferModel(0.60, 0.60),
        new TireSlipCurveModel(TreadPreset.NITRILE_CARPET),
        new TerrainBumpHeightmap().addCableProtector("cable", 3.0, 0.0, 3.4, 8.0, 0.04));
```

**Check it:** The two distances match your wheels, and not the outside of the bumpers.

**If it does not work:** If you do not know your floor yet, use an empty `new TerrainBumpHeightmap()`. It is flat.
{% endstep %}

{% step %}
### Check the path

```java
ValidationReport report =
    validator.validate(
        waypoints,
        56.0, // robot mass in kg
        new Translation3d(0.0, 0.0, 0.42), // center of gravity
        ValidationLimits.FRC_DEFAULT);

assertTrue(report.feasible(), report.summary());
```

Use the center of gravity for the pose of the mechanisms during the path. A raised elevator needs a higher number.

**Check it:** The test passes for a slow path. When it fails, the message names the reason and the sample.

**If it does not work:**

* **It fails at sample 1**: The path starts with a sudden jump in speed. Check that the first speed is zero.
* **An empty list passes**: Add `assertFalse(waypoints.isEmpty())`, so that a path that did not load cannot pass.
{% endstep %}

{% step %}
### Run it on every change

Most teams keep their code on GitHub. Let **GitHub Actions** run `./gradlew test` for every change. WPILib explains [how to set this up](https://docs.wpilib.org/en/stable/docs/software/advanced-gradlerio/robot-code-ci.html).

**Check it:** A pull request with a path that is too fast shows a red cross.

**If it does not work:** If the action does not start, the workflow file has to be in `.github/workflows`.
{% endstep %}
{% endstepper %}

## When a path fails

* **`Tip risk exceeded`**: Lower the maximum acceleration, or keep the elevator down while driving.
* **`Traction demand exceeded tire grip`**: Lower the maximum acceleration.
* **`Terrain tilt exceeded limit`**: Drive around the bump, or cross it straight.

## Your own limits

`new ValidationLimits(0.75, 0.90, 12.0)` is stricter than the default. The numbers are the tip risk, the share of the best grip, and the tilt in degrees. `FRC_DEFAULT` is `0.85`, `0.95` and `22.0`.

The validator looks at one point after the other. It does not know the springs in your bumpers, a push from another robot, or how well your robot follows the path.
