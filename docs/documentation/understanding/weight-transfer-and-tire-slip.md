---
description: Why tall robots tip, why spinning wheels are slow, and how YACS calculates both.
icon: scale-balanced
---

# Weight transfer, tipping and tire grip

## Weight moves when you turn

A robot that stands still spreads its weight over four wheels. When it turns, it wants to go straight on. The load moves to the wheels on the outside.

Three things decide how much load moves:

* **Acceleration**: A harder turn moves more.
* **Height of the center of gravity**: A higher balance point moves more.
* **Distance between the wheels**: A wider robot moves less.

When the inner wheels carry nothing, they lift. From there, the robot can fall over.

## The tipping point

For a robot with its center of gravity in the middle, the limit is short:

```text
limit = 9.81 x (half the distance between the wheels) / (height of the center of gravity)
```

The mass is not in it. A heavy robot and a light robot of the same shape tip in the same turn.

<figure><img src="../.gitbook/assets/yacs-tip-limit.svg" alt="Bar chart for a robot with 0.60 m between the wheels. With the center of gravity at 0.25 m, wheels lift at 11.8 meters per second squared. At 0.42 m they lift at 7.0, and at 0.65 m at 4.5."><figcaption><p>Calculated with <code>DynamicWeightTransferModel</code>. The unit is meters per second, per second.</p></figcaption></figure>

Raising the elevator cuts the limit to less than half. That is why many teams lower it before they drive.

## Tip risk

`DynamicWeightTransferModel` returns the four wheel loads and a **tip risk**. `0.0` means that all wheels carry the same. `1.0` means that a pair of wheels lifts. The value never goes above `1.0`.

The model also knows slopes. On a ramp, gravity pulls the robot sideways, and the limit is lower.

## Tires slip a little before they hold

A tire pushes only when it turns slightly faster than the floor moves. This difference is called **slip**. With nitrile tread, the grip is best at about 12% slip.

Beyond that point the tire slides, and the grip falls. A wheel that spins freely has only three quarters of its best grip. So full throttle can be slower than a gentle start. It also ruins the odometry, because the wheels turn further than the robot moves.

`TireSlipCurveModel` contains this curve for four kinds of tread.

## Does the robot slide or tip?

Nitrile tread can push with 1.25 times the weight. That is enough for 12.3 m/s/s. The robot in the picture tips before that, at every height. With worn tread, it slides at 8.0 m/s/s. So it slides first with the elevator down, and still tips first with the elevator halfway or all the way up.

`PathTrajectoryValidator` checks both limits at every point of a path.

## What the model leaves out

* **Time**: It calculates each moment alone. A short jerk counts as much as a long turn.
* **Springs**: The frame is stiff, and tires do not compress.
* **Falling**: It tells you that a wheel lifts, but not how the robot falls afterwards. When a wheel lifts, its load is set to zero and the others share the weight.

## Use it

* Tutorial: [Find the tipping point](../tutorials/first-cad-sim/step-3-find-the-tipping-point.md)
* Guide: [How do I simulate bumps and tire grip?](../how-to/simulate-bumps-and-tire-slip.md)
* Classes: [`yacsim.core.physics`](../../api-reference/packages/yacsim-core-physics.md)
