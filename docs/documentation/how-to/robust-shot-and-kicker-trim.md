---
description: Compare shots, and choose the one that still scores when the shooter is a little off.
icon: crosshairs
---

# How do I pick a shot that forgives small errors?

Many shots reach the same goal: flat and fast, or steep and slow. No shooter repeats a shot perfectly. `RobustShotSelector` finds the shot that lands close to the goal even when speed and angle are a little off.

{% stepper %}
{% step %}
### List the shots your robot can do

Each `ShotCandidate` has a speed in m/s, a hood angle and a backspin in rad/s:

```java
List<ShotCandidate> candidates =
    List.of(
        new ShotCandidate(7.5, Math.toRadians(62.0), 50.0),
        new ShotCandidate(8.5, Math.toRadians(68.0), 50.0),
        new ShotCandidate(9.0, Math.toRadians(70.0), 50.0));
```

**Check it:** Your shooter can reach every speed and every angle in the list.

**If it does not work:** If you do not know the speeds, measure some first. See [How do I match the ball simulation to real shots?](calibrate-ballistics-and-replay-wpilog.md)
{% endstep %}

{% step %}
### Let YACS choose

```java
Optional<EvaluatedShot> best =
    RobustShotSelector.selectMostRobust(
        ProjectileSpec.frcFuel2026(),
        AerodynamicCorrectionConfig.frcFuelHighFidelity(),
        0.65, // height of the shooter in meters
        1.83, // height of the goal in meters
        4.0, // distance to the goal in meters
        0.25, // typical speed error in m/s
        Math.toRadians(1.0), // typical angle error
        candidates);
```

It simulates every candidate, then repeats it with a slightly different speed and angle. The shot with the lowest `robustnessCost()` wins. The cost adds the distance to the goal and the effect of both errors.

**Check it:** The winner is the shot with 8.5 m/s and 68 degrees. It lands at 4.03 m with a cost of 0.31.

**If it does not work:** The result is empty when no candidate reaches the height of the goal. Add faster shots.
{% endstep %}

{% step %}
### Save the result

Repeat this for several distances on your computer, and put the winners into a table in your robot code. Every call simulates several flights, so do not run it in the robot loop.

**Check it:** Speed and angle change slowly from one distance to the next.

**If it does not work:** A sudden jump means that two very different shots cost almost the same. Remove one kind from the list.
{% endstep %}
{% endstepper %}

## Shooters that keep one speed

Some shooters keep the flywheel at one speed and change only the hood. `ConstantRpmKickerTrimModel` calculates the hood angle for them:

```java
ConstantRpmKickerTrimModel shooter =
    new ConstantRpmKickerTrimModel(
        14.0, // speed of the ball in m/s
        Math.toRadians(39.5), // lowest hood angle
        Math.toRadians(73.5)); // highest hood angle

shooter.setEventExitVelocityTrim(0.95); // the balls at this event fly 5% slower
LaunchOutput output = shooter.compute(6.0, 55.0);
```

The first number of `compute` is the horizontal speed that you want, and the second is the backspin. Here the ball leaves with 13.3 m/s at 63 degrees.

The trim is one number that you can change at an event. YACS keeps it between `0.80` and `1.20`.
