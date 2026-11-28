# Robust Shot Selection & Kicker Trim

Use this guide to pick shooter launch parameters that tolerate real-match range, speed, and wind errors, and to run a constant-RPM flywheel with hood and kicker trim.

## Before you start

This guide assumes you already have `YACSim-core` configured and a working `ProjectilePhysicsSim` (see [3D Ballistics & AdvantageScope Export](ballistics-and-advantagescope.md)).

## Configure robust selection and kicker trim

{% stepper %}
{% step %}
### Rank candidate shots by perturbation sensitivity

`RobustShotSelector` evaluates candidate launch pitches and exit speeds under finite-difference perturbations in distance, exit speed, and wind. Instead of choosing the lowest-energy shot, it picks the candidate with the smallest worst-case miss sensitivity.

```java
// Fragment: evaluate shot candidates in your shooter lookup builder (package first.robot.ballistics)
import java.util.List;
import yacsim.core.ballistics.RobustShotSelector;
import yacsim.core.ballistics.RobustShotSelector.ShotCandidate;
import yacsim.core.ballistics.RobustShotSelector.ShotEvaluation;

ShotEvaluation best =
    RobustShotSelector.selectMostRobust(
        List.of(
            new ShotCandidate(35.0, 14.5),
            new ShotCandidate(52.0, 15.8),
            new ShotCandidate(65.0, 17.2)),
        (pitchDeg, speedMps, rangeDeltaM, windMps) -> {
          // Replace with your YACSim ProjectilePhysicsSim miss-distance query
          double rad = Math.toRadians(pitchDeg);
          double nominalRange = (speedMps * speedMps * Math.sin(2.0 * rad)) / 9.80665;
          return Math.abs((nominalRange + windMps * 0.25) - (4.5 + rangeDeltaM));
        });
```

**Check it:** Print `best.candidate()` and `best.sensitivityScore()`. Confirm the selector chooses the candidate with the lowest combined sensitivity across positive and negative perturbations rather than blindly picking the fastest or slowest launch speed.
{% endstep %}

{% step %}
### Compute hood pitch and kicker trim at constant flywheel RPM

`ConstantRpmKickerTrimModel` holds the main flywheel at a fixed RPM so recovery time between shots stays minimal, then solves the clamped hood pitch and kicker exit-speed trim needed to achieve a desired horizontal travel speed.

```java
// Fragment: solve hood pitch and kicker trim for a fixed-TOF horizontal speed
import yacsim.core.ballistics.ConstantRpmKickerTrimModel;
import yacsim.core.ballistics.ConstantRpmKickerTrimModel.TrimSolution;

ConstantRpmKickerTrimModel trimModel =
    new ConstantRpmKickerTrimModel(
        15.0, // nominalExitSpeedMps at constant flywheel RPM
        1.5,  // maxKickerTrimMps (+/- trim authority)
        25.0, // minHoodPitchDeg
        70.0  // maxHoodPitchDeg
        );

TrimSolution solution = trimModel.solve(9.5);
```

**Check it:** Verify `solution.hoodPitchDeg()` stays within `[25.0, 70.0]` and `solution.kickerTrimMps()` stays within `[-1.5, 1.5]`. Test an unreachable horizontal speed (such as `25.0 m/s`) and confirm `solution.saturated()` reports `true` instead of returning `NaN`.
{% endstep %}
{% endstepper %}

## If it did not work

- **`RobustShotSelector` throws `IllegalArgumentException`:** Ensure the candidate list is non-empty and every candidate has finite positive exit speed and finite pitch angle.
- **Shots fall short on a fresh field carpet or worn game pieces:** Pair `ConstantRpmKickerTrimModel` with YAECE's `EventBallisticTrim` so your pit crew can apply a single scalar trim multiplier per event without rebuilding the whole lookup table.
- **High-angle shots hit ceiling trusses in simulation:** Clamp your candidate pitch list to your robot's real mechanical hood travel before calling `RobustShotSelector.selectMostRobust(...)`.
