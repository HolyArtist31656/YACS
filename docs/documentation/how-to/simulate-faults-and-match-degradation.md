---
description: Stop a simulated robot for a while, or let it get slower during the match.
icon: triangle-exclamation
---

# How do I simulate a robot that breaks down?

Robots brown out, lose a cable or get slower when the battery is empty. If your code reacts to other robots, test it with a robot that stops. YACS has two small models for that.

{% stepper %}
{% step %}
### Let a robot stop

`SimulatedRobotFaultModel` drives a robot, stops it at one time and starts it again at another:

```java
SimulatedRobotFaultModel partner =
    new SimulatedRobotFaultModel(
        new Pose2d(-6.0, 0.0, new Rotation2d()),
        5.0, // the fault starts after 5 seconds
        8.0, // the robot recovers after 8 seconds
        2.0); // it rolls out at 2 m/s/s

Pose2d partnerPose = partner.step(timeSeconds, 2.0, 0.0, 0.0);
```

Call `step` once per loop. The numbers after the time are the speeds it wants: `vx`, `vy` and `omega`.

**Check it:** At 5 seconds the robot is at X = 4 m. It rolls almost 1 m further, stands still, and drives on after 8 seconds.

**If it does not work:** `isFaultActive()` tells you whether the fault runs. If it never does, the time you pass does not increase.
{% endstep %}

{% step %}
### Let a robot get slower

`MatchDegradationSimModel` answers one question: how long does one scoring cycle take at this time of the match?

```java
MatchDegradationSimModel degradation =
    new MatchDegradationSimModel(
        8.0, // a normal cycle takes 8 seconds
        60.0, // the robot gets slower after 60 seconds
        1.5, // at worst, a cycle takes 1.5 times as long
        60.0); // it takes 60 seconds to get there

double cycleSeconds = degradation.simulatedCycleTimeSeconds(timeSeconds);
```

**Check it:** The result is `8.0` at 60 seconds, `10.0` at 90 seconds and `12.0` from 120 seconds on.

**If it does not work:** The third number is a factor and cannot be less than `1.0`.
{% endstep %}

{% step %}
### Test your reaction

Run your strategy code with these values in a JUnit test, and check what it decides. For example, your robot should drive around a partner that stands still.

**Check it:** The test passes with the fault, and also without it.

**If it does not work:** Print the pose and `currentSpeedMps()` of the partner in every loop. Then compare the time at which your code reacts.
{% endstep %}
{% endstepper %}

Both models only calculate numbers. They do not change your robot, its motors or its battery.
