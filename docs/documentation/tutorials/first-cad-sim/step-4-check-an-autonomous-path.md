---
description: Let a test refuse a path that would tip or slide the robot.
icon: route
---

# Check an autonomous path

A path can look fine on the screen and still tip the robot. In this step a test drives along a path on paper. It fails when one point asks for too much.

{% stepper %}
{% step %}
### Create the test

Create `src/test/java/first/robot/PathTest.java`:

```java
package first.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yacsim.core.physics.DynamicWeightTransferModel;
import yacsim.core.physics.PathTrajectoryValidator;
import yacsim.core.physics.PathTrajectoryValidator.TrajectoryWaypoint;
import yacsim.core.physics.PathTrajectoryValidator.ValidationLimits;
import yacsim.core.physics.PathTrajectoryValidator.ValidationReport;
import yacsim.core.physics.TerrainBumpHeightmap;
import yacsim.core.physics.TireSlipCurveModel;
import yacsim.core.physics.TireSlipCurveModel.TreadPreset;

class PathTest {
  private final PathTrajectoryValidator validator =
      new PathTrajectoryValidator(
          new DynamicWeightTransferModel(0.60, 0.60),
          new TireSlipCurveModel(TreadPreset.NITRILE_CARPET),
          new TerrainBumpHeightmap());

  /** Speeds up for 0.5 s and slows down for 0.5 s, with one sample every 20 ms. */
  private static List<TrajectoryWaypoint> dash(double accelerationMps2) {
    List<TrajectoryWaypoint> path = new ArrayList<>();
    double x = 2.0;
    double speed = 0.0;
    for (int i = 0; i <= 50; i++) {
      path.add(
          new TrajectoryWaypoint(
              i * 0.02,
              new Pose2d(x, 4.0, new Rotation2d()),
              new ChassisVelocities(speed, 0.0, 0.0)));
      speed += (i < 25 ? accelerationMps2 : -accelerationMps2) * 0.02;
      x += speed * 0.02;
    }
    return path;
  }

  private ValidationReport check(double accelerationMps2) {
    ValidationReport report =
        validator.validate(
            dash(accelerationMps2),
            56.0,
            new Translation3d(0.0, 0.0, 0.42),
            ValidationLimits.FRC_DEFAULT);
    System.out.println(report.summary());
    return report;
  }

  @Test
  void calmPathIsSafe() {
    assertTrue(check(3.0).feasible());
  }

  @Test
  void hardPathIsRefused() {
    assertFalse(check(7.0).feasible());
  }
}
```

Run **WPILib: Test Robot Code**.

**Check it:** The build succeeds.

**If it does not work:** If `yacsim.core.physics` is missing, the vendordep is not installed. See [Install YACS](../install-yacs.md).
{% endstep %}

{% step %}
### Understand the path

A path is a list of `TrajectoryWaypoint`. Each one has a time, a pose on the field and a speed. The speed is **field-relative**: `vx` points away from the blue wall, no matter where the robot looks.

`dash(3.0)` speeds up with 3 m/s/s for half a second, then slows down again.

`PathTrajectoryValidator` gets the acceleration from the change in speed. For every point it asks three questions:

* **Does it tip?** The limit is a tip risk of `0.85`. At `1.0` a wheel lifts.
* **Does it slide?** The limit is `0.95` of the best grip.
* **Is the floor too steep?** The limit is 22 degrees.

These limits are `ValidationLimits.FRC_DEFAULT`.

**Check it:** Open `build/reports/tests/test/index.html` in a browser and click `PathTest`. The output shows `Feasible` for one test and `Tip risk exceeded at sample 1` for the other.

**If it does not work:** If the page is empty, run the tests once more. Gradle skips tests when nothing changed.
{% endstep %}

{% step %}
### Find the fastest safe start

Change the `3.0` in `calmPathIsSafe` to `5.0`, then to `6.5`.

**Check it:** `5.0` passes and `6.5` fails. This robot tips at 7.0 m/s/s, and the limit keeps 15% away from that. So the highest value that passes is just below 6.0.

**If it does not work:** If `6.5` passes, check the center of gravity. It has to be `0.42` m high.
{% endstep %}
{% endstepper %}

You finished the tutorial. You can load CAD, show it in 3D, and test how a robot drives.

## Where to go from here

* Use your own robot: [How do I export my robot from Onshape?](../../how-to/export-onshape-and-cameras.md)
* Check your real paths: [How do I check my autonomous paths before a competition?](../../how-to/validate-yapl-trajectories-in-ci.md)
* Find out why robots tip: [Weight transfer, tipping and tire grip](../../understanding/weight-transfer-and-tire-slip.md)
