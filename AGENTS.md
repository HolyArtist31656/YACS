# Agent Instructions (YACSim / YACS)

Yet Another CAD Simulator (`HolyArtist31656/YACS`): Java 25, WPILib `2027.0.0-alpha-8`, Commands v3-only, LGPL-3.0-or-later, zero third-party runtime JARs.

## Source of truth

- Core Java lives in `yacsim/java/`, vendordep build and JUnit 5 tests in `vendordep/`, Python Onshape exporters in `tools/onshape-exporter/` and `tools/onshape-field-exporter/`.
- Human documentation lives under `docs/` (`docs/documentation/SUMMARY.md`). Keep `docs/api-reference/README.md` and `docs/changelog/README.md` synced when adding packages or features.

## Build and verify

```sh
cd vendordep && ./gradlew spotlessCheck test javadoc generateVendordepJson
pytest tools/onshape-exporter tools/onshape-field-exporter
```

- Spotless enforces Google Java Format (`1.28.0`, 100-character max line length).
- Pure-Java unit tests do not load native `DataLogJNI`; use `DataLogReader(ByteBuffer)` with pure-Java WPILOG v1.0 buffers for binary replay tests.

## WPILib 2027 alpha-8 gotchas

- Keep `"wpilibYear": "2027_alpha7"` in vendordep JSON manifests until GradleRIO updates it.
- WPILib NWU conventions: positive pitch tilts nose down (gravity pulls +X), positive roll tilts right side down (gravity pulls -Y). Always verify coordinate signs with unit tests.
- Keep hot-path RK4 and OBB SAT loops allocation-free (reuse scratch arrays).

## Architecture and boundaries

- `yacsim.core.sensors` owns non-camera 3D environment and chassis physics (`QuestNavSim`, `Lidar3dSim`, `FrictionCircleSlipModel`, `DynamicWeightTransferModel`, `TerrainBumpHeightmap`).
- Camera and AprilTag simulation lives exclusively in `YALL` (`yall.sim.VisionSim`); do not re-add camera simulators here.
- `yacsim.core.ballistics` owns RK4 drag/Magnus/spin-decay physics, `RobustShotSelector`, `ConstantRpmKickerTrimModel`, and `BallisticCalibrationFitter`.

## Git and PRs

- One feature per branch and PR; squash-merge into `main`.
- Zero em-dashes in documentation; follow `yams-docs-review` conventions (`SystemCore`, `first.robot`, GitBook steppers with `**Check it:**`).
