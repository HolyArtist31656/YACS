---
description: Get a warning when two parts touch or the robot reaches too far.
icon: burst
---

# How do I find collisions between mechanisms?

YACS puts a box around every part and checks in every loop whether two boxes overlap. It also checks how far the robot reaches outside its frame. You find a crash in simulation instead of in the pit.

{% stepper %}
{% step %}
### Set the limits

FRC rules limit how far and how high a robot may reach. Set both limits in meters when you load the robot:

```java
CadRobotConfig config =
    CadRobotConfig.fromManifest(folder.resolve("yacsim-robot.json"))
        .withExtensionMargin(0.30, 1.98)
        .ignoreRestingOverlaps();
```

* **`withExtensionMargin(0.30, 1.98)`**: 0.30 m outside the frame, 1.98 m above the floor. Take the numbers from this year's game manual.
* **`ignoreRestingOverlaps()`**: Parts that already touch at the start do not count. Boxes are larger than the real parts, so this is common.

A manifest from the Onshape script already sets 0.35 m and 1.85 m. Your call replaces those numbers.

**Check it:** The console lists every pair it ignores as `Auto-ignored resting OBB overlap`. If nothing touches at the start, it lists nothing.

**If it does not work:** If two parts still report a false collision, add `.ignoreCollisionPair("Arm", "Intake")`.
{% endstep %}

{% step %}
### Look at the result

In AdvantageScope, open `YACSim` in the list on the left:

* **`CollisionActive`**: `true` while anything touches or reaches too far.
* **`CollisionDetails`**: The names of both parts and how deep they overlap. `ExtensionEnvelope` stands for the limits.

**Check it:** Move a mechanism beyond the limit. `CollisionActive` changes to `true`.

**If it does not work:** YACS does not check a part against its own parent. An arm on an elevator cannot collide with that elevator.
{% endstep %}

{% step %}
### React in robot code

`CadCollisionTriggers` turns a collision into a Commands v3 `Trigger`:

```java
CadCollisionTriggers.onCollisionBetween(cad, "Arm", "Intake").onTrue(intake.stow());
CadCollisionTriggers.onExtensionViolation(cad).onTrue(elevator.goDown());
```

`cad` is your `CadRobotSimulator`. `stow()` and `goDown()` are commands of your own robot. These triggers exist only in simulation, so do not use them as the only protection.

**Check it:** Cause the collision again. The command runs.

**If it does not work:** `Scheduler.getDefault().run()` has to be in `robotPeriodic()`. Without it, no trigger is read.
{% endstep %}

{% step %}
### Let a test find it

A test can move a mechanism through its whole range. This one uses the robot from the [first tutorial](../tutorials/first-cad-sim/README.md) and a limit of 1.0 m:

```java
@Test
void elevatorStaysBelowTheLimit() throws IOException {
  double[] height = {0.0};
  CadRobotConfig config =
      CadRobotConfig.fromManifest(Path.of("src/main/deploy/yacsim/yacsim-robot.json"))
          .withExtensionMargin(0.30, 1.0)
          .withComponentPoseSupplier(
              "Elevator",
              YamsMechanismBridge.fromDistanceSupplier(
                  () -> Meters.of(height[0]), new Translation3d(0.0, 0.0, 0.18), MotionAxis.Z));

  try (CadRobotSimulator cad = new CadRobotSimulator(config, false)) {
    for (height[0] = 0.0; height[0] <= 0.8; height[0] += 0.02) {
      cad.simIterate();
      assertFalse(cad.hasExtensionViolation(), "Too high at " + height[0] + " m");
    }
  }
}
```

The `false` in `new CadRobotSimulator(config, false)` turns off NetworkTables, so the test needs no robot program.

**Check it:** The test fails at a height of about 0.66 m. The carriage is 0.18 m tall and starts at 0.18 m. With `1.98` as the limit, the test passes.

**If it does not work:** If it cannot find the file, run the test from the project folder.
{% endstep %}
{% endstepper %}

A box is a rough shape. YACS can report a collision between two parts that miss each other by a few centimeters. It does not calculate the forces of an impact.
