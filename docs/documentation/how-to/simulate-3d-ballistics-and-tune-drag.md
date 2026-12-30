---
description: Shoot a game piece with air drag and spin, and see where it lands.
icon: baseball
---

# How do I simulate a shot?

`ProjectilePhysicsSim` calculates the flight of a game piece. It knows gravity, air drag, spin, walls and goals. You can use it to plan a shot or to shoot in simulation.

{% stepper %}
{% step %}
### Describe the game piece

```java
ProjectileSpec ball = ProjectileSpec.frcFuel2026();
```

This is the FUEL ball from 2026: 0.22 kg with a radius of 7.5 cm. For another game piece, call `new ProjectileSpec(...)` with its mass, radius and drag.

**Check it:** `ball.massKg()` returns `0.22`.

**If it does not work:** If you do not know the drag coefficient, start with `0.47`, the value for a smooth ball.
{% endstep %}

{% step %}
### Ask where a shot lands

```java
double speed = 8.0; // m/s
double hood = Math.toRadians(62.0);

ProjectilePhysicsSim sim = new ProjectilePhysicsSim();
Optional<LandingObservation> landing =
    sim.simulateToLanding(
        ball,
        new Translation3d(0.0, 0.0, 0.65), // where the ball leaves the robot
        new Translation3d(speed * Math.cos(hood), 0.0, speed * Math.sin(hood)),
        new Translation3d(0.0, -50.0, 0.0), // backspin in rad/s
        1.83, // height of the goal in meters
        0.005, // time step in seconds
        5.0); // stop after 5 seconds
```

The result has the distance, the flight time, the speed and the angle at which the ball comes down.

**Check it:** `landing.get().horizontalRangeMeters()` is about 4.1 m.

**If it does not work:**

* **The result is empty**: The ball never reaches the height of the goal. Shoot faster or steeper.
* **The spin has no effect**: For a shot along X, backspin is a negative number around Y.
{% endstep %}

{% step %}
### Shoot in simulation

Add a goal, launch the ball once, and step the simulation in every loop:

```java
sim.addObstacle(
    FieldObstacle3d.axisAlignedTarget(
        "goal", new BoundingBox3d(4.0, -0.6, 1.6, 5.2, 0.6, 1.83)));

// When the robot shoots:
sim.launch(ball, position, velocity, spin);

// In simulationPeriodic():
sim.step(0.02);
int scored = sim.getScoredCount();
```

`position`, `velocity` and `spin` are `Translation3d` values as in the step before. Measure them from the same point as the goal. In WPILib 2027 that is the center of the field, with X toward the blue wall. Add the speed of the robot to the velocity if it shoots while it drives.

**Check it:** With the shot from the step before, `getScoredCount()` returns `1` after about a second.

**If it does not work:** `axisAlignedTarget` counts a ball as scored. `axisAlignedObstacle` only makes it bounce.
{% endstep %}

{% step %}
### Show the ball in AdvantageScope

```java
TrajectoryArcPublisher arcs = new TrajectoryArcPublisher("YACSim");

arcs.publishPredictedArc(sim.predictArc(ball, position, velocity, spin, 0.02, 100));
arcs.publishActiveProjectiles(sim);
```

Create the publisher once. Call the other two lines in every loop.

**Check it:** Drag `YACSim/Ballistics/PredictedArc` onto the 3D field and show it as a trajectory. Show `ActiveProjectiles` as a game piece.

**If it does not work:** If the topics are missing, the publish methods did not run yet.
{% endstep %}
{% endstepper %}

## Small effects of the air

`new ProjectilePhysicsSim().withAerodynamicCorrections(AerodynamicCorrectionConfig.frcFuelHighFidelity())` adds buoyancy, the air that moves along with the ball, and the slow loss of spin. For a FUEL ball they change the distance by 1% to 2%, so begin without them.

The drag coefficient matters much more. [How do I match the ball simulation to real shots?](calibrate-ballistics-and-replay-wpilog.md) shows how to find yours.
