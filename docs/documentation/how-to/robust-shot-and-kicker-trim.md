# Robust Shot Selection & Kicker Trim

Use this guide to pick shooter launch parameters that tolerate real-match exit-speed and hood-angle errors, and to run a constant-RPM flywheel with hood and kicker trim.

## Before you start

This guide assumes you already have `YACSim-core` configured and a working `ProjectilePhysicsSim` (see [3D Ballistics & AdvantageScope Export](simulate-3d-ballistics-and-tune-drag.md)).

## Configure robust selection and kicker trim

{% stepper %}
{% step %}
### Rank candidate shots by perturbation sensitivity

`RobustShotSelector` evaluates candidate `(launchSpeedMps, hoodPitchRad, backspinRadPerSec)` shots via RK4 under finite-difference speed and pitch disturbances, selecting the candidate that minimizes landing range error plus sensitivity cost.

```java
// Fragment: evaluate shot candidates in your shooter lookup builder (package first.robot.ballistics)
import java.util.List;
import java.util.Optional;
import yacsim.core.ballistics.AerodynamicCorrectionConfig;
import yacsim.core.ballistics.ProjectileSpec;
import yacsim.core.ballistics.RobustShotSelector;
import yacsim.core.ballistics.RobustShotSelector.EvaluatedShot;
import yacsim.core.ballistics.RobustShotSelector.ShotCandidate;

Optional<EvaluatedShot> best =
    RobustShotSelector.selectMostRobust(
        ProjectileSpec.frcFuel2026(),
        AerodynamicCorrectionConfig.frcFuelHighFidelity(),
        0.65, // launchHeightMeters
        2.0,  // targetHeightMeters
        4.0,  // targetRangeMeters
        0.25, // sigmaSpeedMps
        Math.toRadians(1.0), // sigmaPitchRad
        List.of(
            new ShotCandidate(11.0, Math.toRadians(45.0), 50.0),
            new ShotCandidate(12.5, Math.toRadians(60.0), 65.0),
            new ShotCandidate(14.0, Math.toRadians(70.0), 75.0)));
```

**Check it:** Confirm `best.isPresent()` is `true` and inspect `best.get().robustnessCost()` along with `speedSensitivityMetersPerMps()` and `pitchSensitivityMetersPerRad()`.
{% endstep %}

{% step %}
### Compute hood pitch and trimmed exit speed at constant flywheel RPM

`ConstantRpmKickerTrimModel` holds the main flywheel at a fixed RPM so recovery time between shots stays minimal, then computes the clamped hood pitch and event-trimmed exit speed for a desired horizontal speed.

```java
// Fragment: solve hood pitch and trimmed exit speed on SystemCore
import yacsim.core.ballistics.ConstantRpmKickerTrimModel;
import yacsim.core.ballistics.ConstantRpmKickerTrimModel.LaunchOutput;

ConstantRpmKickerTrimModel trimModel =
    new ConstantRpmKickerTrimModel(
        14.0,                 // nominalFlywheelSpeedMps
        Math.toRadians(39.5), // minHoodPitchRad
        Math.toRadians(73.5)  // maxHoodPitchRad
        );
trimModel.setEventExitVelocityTrim(0.95);
LaunchOutput out = trimModel.compute(6.0, 55.0);
```

**Check it:** Verify `out.effectiveExitSpeedMps()` equals `14.0 * 0.95` (`13.3 m/s`) and `out.hoodPitchRad()` stays clamped inside `[39.5 deg, 73.5 deg]`.
{% endstep %}
{% endstepper %}

## If it did not work

- **`RobustShotSelector.selectMostRobust(...)` returns `Optional.empty()`:** Verify at least one candidate has enough exit speed to reach `targetHeightMeters` at `targetRangeMeters` under `ProjectileSpec.frcFuel2026()`.
- **Shots fall short on worn game pieces:** Adjust `setEventExitVelocityTrim(...)` (clamped `[0.80, 1.20]`) and match the same scale factor in YAECE's `EventBallisticTrim` so pit tuning takes one number per event.
- **`ConstantRpmKickerTrimModel` throws `IllegalArgumentException`:** Pass hood angles in radians (`Math.toRadians(...)`), not degrees, with `0 < minHoodPitchRad < maxHoodPitchRad < pi/2`.
