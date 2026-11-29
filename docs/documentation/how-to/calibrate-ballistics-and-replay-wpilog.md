# How do I calibrate 3D ballistics with holdout validation and verify .wpilog replay?

Use this guide to fit empirical shooter drag and spin-decay coefficients from test shots, publish throttled 3D arcs to AdvantageScope, and verify bit-exact `.wpilog` replay in CI.

## Before you start

This guide assumes you already have a working `ProjectilePhysicsSim` (see [How do I simulate 3D ballistics and tune drag?](simulate-3d-ballistics-and-tune-drag.md)).

## Calibrate and verify replay

{% stepper %}
{% step %}
### Enable high-fidelity RK4 aerodynamics with `AerodynamicCorrectionConfig`

For light hollow FRC game pieces, buoyancy, sphere added mass, and exponential spin decay shift long-range landing distance by roughly 5 percent. Enable them with `AerodynamicCorrectionConfig.frcFuelHighFidelity()`.

```java
// Fragment: configure high-fidelity RK4 ballistics (package first.robot.ballistics)
import yacsim.core.ballistics.AerodynamicCorrectionConfig;
import yacsim.core.ballistics.ProjectilePhysicsSim;

ProjectilePhysicsSim sim =
    new ProjectilePhysicsSim()
        .withAerodynamicCorrections(AerodynamicCorrectionConfig.frcFuelHighFidelity());
```

**Check it:** Run two launches at `dt = 0.002 s` and `dt = 0.001 s` and confirm landing range converges within `1 cm`.
{% endstep %}

{% step %}
### Fit empirical drag and Magnus coefficients with 25% holdout validation

`BallisticCalibrationFitter` splits measured test shots into 75% training and 25% holdout validation sets, returning `Double.NaN` for validation RMSE whenever `valCount == 0` so under-sampled datasets never report a misleading `0.0 m` error.

```java
// Fragment: calibrate against logged range and entry-angle observations
import java.util.List;
import yacsim.core.ballistics.BallisticCalibrationFitter;
import yacsim.core.ballistics.ProjectileSpec;

var fit =
    BallisticCalibrationFitter.fit(
        ProjectileSpec.frcFuel2026(),
        List.of(/* add 12 to 20 empirical ShotObservation records */));
```

**Check it:** Collect at least 12 varied-hood shots so `valCount >= 3`, and verify both training RMSE and holdout validation RMSE stay under `0.10 m`.
{% endstep %}

{% step %}
### Verify `.wpilog` binary replay with `DataLogReader` in CI

Pure-Java vendordep tests do not load native `DataLogJNI`, while WPILib's `DataLogReader(ByteBuffer)` is pure Java. Record golden shot outputs into a `.wpilog` buffer and assert `0.0 m` drift and monotonic timestamps on every pull request.

```java
// Fragment: verify DataLogReader binary replay parity in JUnit 5
import org.wpilib.datalog.DataLogReader;
import org.wpilib.datalog.DataLogRecord;

// Feed a WPILOG v1.0 ByteBuffer or recorded file into DataLogReader
// Confirm reader.isValid(), monotonic rec.getTimestamp(), and 0.0 m delta on rec.getDouble().
```

**Check it:** Run `./gradlew test --tests yacsim.core.YacsimWpilogReplayGateTest` inside `vendordep/` and confirm all replay assertions pass.
{% endstep %}
{% endstepper %}

## If it did not work

- **Holdout validation RMSE returns `Double.NaN`:** Provide at least 4 empirical shots so the 25% holdout split has at least one validation sample.
- **`DataLogWriter` throws `UnsatisfiedLinkError` in unit tests:** `DataLogWriter` calls native `DataLogJNI`; use `DataLogReader(ByteBuffer)` in pure-Java library tests, or enable WPILib desktop JNI in full robot projects.
