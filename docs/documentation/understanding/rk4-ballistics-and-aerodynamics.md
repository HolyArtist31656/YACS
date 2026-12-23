---
description: What air and spin do to a game piece, and how YACS calculates its flight.
icon: wind
---

# How a game piece flies

In physics class, a ball flies along a perfect curve that depends only on speed and angle. That works for a steel ball. A foam ball is light and large, so the air changes its flight.

<figure><img src="../.gitbook/assets/yacs-ball-flight.svg" alt="Side view of the same shot twice: 12 meters per second at 55 degrees. Without air the ball comes down to a goal height of 1.83 m after 12.8 m. With air drag it comes down after 10.0 m."><figcaption><p>Calculated with <code>ProjectilePhysicsSim</code> for a 2026 FUEL ball.</p></figcaption></figure>

## Air drag

Drag pushes against the direction of flight. It grows with the square of the speed: twice as fast means four times the drag. So a fast shot loses more than a slow one.

For a FUEL ball at 55 degrees, the simulation gives these distances:

| Speed | No air | With air |
| --- | --- | --- |
| 8 m/s | 5.0 m | 4.4 m |
| 10 m/s | 8.5 m | 7.1 m |
| 12 m/s | 12.8 m | 10.0 m |

The **drag coefficient** describes how slippery the shape is. A smooth ball has about `0.47`. Holes and seams change it, so measure your own.

## Spin

A ball that spins pushes air to one side and moves to the other. This is the **Magnus effect**. Backspin lifts the ball, so it flies longer and comes down more steeply. Topspin pushes it down.

With 120 rad/s of backspin, the 12 m/s shot flies 7 cm further and comes down about half a degree steeper. The effect is small for this ball. A lighter ball with more spin shows it much more.

## Small effects

`AerodynamicCorrectionConfig` adds three more:

* **Buoyancy**: Air carries the ball a little, as water carries a swimmer. For FUEL, that is 1.0% of its weight.
* **Added mass**: The ball has to move some air out of the way. It feels 0.5% heavier when it speeds up or slows down.
* **Spin decay**: The spin gets slower during the flight.

Together they change the distance of a FUEL shot by 0.7% to 2%. They are off by default.

## How YACS calculates the flight

There is no simple formula for a flight with drag. YACS moves the ball in small time steps instead. In every step it looks at the forces at four moments and takes a weighted average. This method is called **RK4**, short for Runge-Kutta of fourth order. It stays accurate with steps of 5 ms.

The same inputs always give the same result, so you can test shots in CI.

## What the model leaves out

* **Wind** and turbulence.
* **Shape changes**: A ball that is squeezed by the shooter flies differently for a moment.
* **Balls that hit each other**: `ProjectilePhysicsSim` treats every ball alone.

## Use it

* Guide: [How do I simulate a shot?](../how-to/simulate-3d-ballistics-and-tune-drag.md)
* Guide: [How do I match the ball simulation to real shots?](../how-to/calibrate-ballistics-and-replay-wpilog.md)
* Classes: [`yacsim.core.ballistics`](../../api-reference/packages/yacsim-core-ballistics.md)
