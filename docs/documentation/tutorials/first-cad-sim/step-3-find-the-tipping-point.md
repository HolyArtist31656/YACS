---
description: Test which turns lift the wheels, and how much grip the tires have.
icon: scale-unbalanced
---

# Find the tipping point

A tall robot tips in a hard turn. YACS can tell you how hard is too hard. You ask it in a **unit test**: a small program that checks your code in a few seconds. WPILib uses JUnit for this.

{% stepper %}
{% step %}
### Create the test

Create `src/test/java/first/robot/ChassisTest.java`:

```java
package first.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.physics.DynamicWeightTransferModel;
import yacsim.core.physics.DynamicWeightTransferModel.CornerLoads;
import yacsim.core.physics.TerrainBumpHeightmap;
import yacsim.core.physics.TerrainBumpHeightmap.ChassisTerrainSample;
import yacsim.core.physics.TireSlipCurveModel;
import yacsim.core.physics.TireSlipCurveModel.TreadPreset;

class ChassisTest {
  private static final double MASS_KG = 56.0;
  private static final double WHEELBASE_METERS = 0.60;
  private static final double TRACKWIDTH_METERS = 0.60;

  /** Center of gravity, measured from the middle of the robot on the floor. */
  private static final Translation3d CENTER_OF_GRAVITY = new Translation3d(0.0, 0.0, 0.42);

  private final DynamicWeightTransferModel weight =
      new DynamicWeightTransferModel(WHEELBASE_METERS, TRACKWIDTH_METERS);

  /** Loads on the four wheels while the robot accelerates to the left on flat carpet. */
  private CornerLoads loadsAt(double leftAccelerationMps2) {
    return weight.compute(MASS_KG, CENTER_OF_GRAVITY, 0.0, leftAccelerationMps2, 0.0, 0.0);
  }

  @Test
  void wheelsStayDownInANormalTurn() {
    CornerLoads loads = loadsAt(4.0);
    System.out.println(loads);
    assertFalse(loads.isWheelLifting());
  }

  @Test
  void wheelsLiftInAHardTurn() {
    CornerLoads loads = loadsAt(8.0);
    System.out.println(loads);
    assertTrue(loads.isWheelLifting());
  }

  @Test
  void slidingWheelsHaveLessGrip() {
    TireSlipCurveModel tires = new TireSlipCurveModel(TreadPreset.NITRILE_CARPET);
    double best = tires.frictionCoefficient(0.12);
    double sliding = tires.frictionCoefficient(1.0);
    System.out.printf("Best grip %.2f, sliding %.2f%n", best, sliding);
    assertTrue(sliding < best);
  }

  @Test
  void cableProtectorTiltsTheRobot() {
    TerrainBumpHeightmap field =
        new TerrainBumpHeightmap().addCableProtector("cable", 3.0, -4.0, 3.4, 4.0, 0.04);
    ChassisTerrainSample sample =
        field.projectPoseToTerrain(
            new Pose2d(2.9, 0.0, new Rotation2d()), WHEELBASE_METERS, TRACKWIDTH_METERS);
    System.out.printf("Pitch %.1f degrees%n", Math.toDegrees(sample.pitchRad()));
    assertTrue(sample.pitchRad() < 0.0, "The nose points up, so the pitch is negative");
  }
}
```

Press <kbd>Ctrl+Shift+P</kbd> and run **WPILib: Test Robot Code**.

**Check it:** The build ends with `BUILD SUCCESSFUL`, so all four tests passed.

**If it does not work:**

* **`package org.junit.jupiter.api does not exist`**: The file is in `src/main`. Move it to `src/test`.
* **A test fails**: Copy the numbers again. They belong together.
{% endstep %}

{% step %}
### Read the wheel loads

Every wheel carries part of the weight. In a turn, the load moves to the outer wheels. `CornerLoads` holds the four loads in newtons.

At 4 m/s/s to the left, the left wheels carry 59 N each and the right wheels 216 N each. All wheels still push on the carpet.

At 8 m/s/s, the left wheels carry nothing. `isWheelLifting()` returns `true`, and `tipRiskRatio()` is `1.0`.

**Check it:** Change the `8.0` in `wheelsLiftInAHardTurn` to `6.0` and run the tests. That test now fails, because this robot tips at 7.0 m/s/s. Change it back.

**If it does not work:** If nothing fails, save the file and run the tests again.
{% endstep %}

{% step %}
### Raise the elevator

An elevator with a game piece raises the **center of gravity**, the balance point of the robot. Change `0.42` in `CENTER_OF_GRAVITY` to `0.65`.

**Check it:** Run the tests. `wheelsStayDownInANormalTurn` still passes at 4 m/s/s, but only just. The limit fell from 7.0 to 4.5 m/s/s.

**If it does not work:** The third number is the height. The first two are forward and left, so leave them at `0.0`.
{% endstep %}

{% step %}
### Look at grip and bumps

The other two tests use the tires and the floor:

* **Grip**: A tire holds best when it slips a little, about 12% for nitrile tread. When it spins freely, its grip falls from 1.25 to 0.94.
* **Bumps**: A cable protector 4 cm high lifts the front wheels first. The robot leans back by 3.8 degrees. In WPILib, that is a negative pitch.

**Check it:** Change the height of the cable protector from `0.04` to `0.0`. The test `cableProtectorTiltsTheRobot` fails, because the floor is flat again.

**If it does not work:** The height is the last number in `addCableProtector`. The four numbers before it are the corners on the floor.
{% endstep %}
{% endstepper %}

The numbers in this test belong to the practice robot. For your own robot, use its mass, wheel distances and center of gravity from CAD.

[Weight transfer, tipping and tire grip](../../understanding/weight-transfer-and-tire-slip.md) explains the physics. Continue with [Check an autonomous path](step-4-check-an-autonomous-path.md).
