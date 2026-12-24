# Agent Instructions (YACSim / YACS)

Yet Another CAD Simulator (`HolyArtist31656/YACS`): Java 25, WPILib `2027.1-1.0-beta`, Commands v3-only, LGPL-3.0-or-later, zero third-party runtime JARs.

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

## WPILib 2027 beta gotchas

- Keep `"wpilibVersion": "2027.1-1"` in vendordep JSON manifests. GradleRIO 2027.1 refuses any file that still has `wpilibYear`.
- Field poses start at the field center with +X toward the blue wall (`FieldOrigin.CENTER_RED`). `FieldOrigin.BLUE` is the 2026 blue corner. A `yacsim-field.json` without `fieldOrigin` counts as `BLUE`.
- `TimedRobot` methods end in `Start` and `End` (`simulationStart`, `teleopEnd`), not `Init` and `Exit`.
- WPILib NWU conventions: positive pitch tilts nose down (gravity pulls +X), positive roll tilts right side down (gravity pulls -Y). Always verify coordinate signs with unit tests.
- Keep hot-path RK4 and OBB SAT loops allocation-free (reuse scratch arrays).

## Architecture and boundaries

- `yacsim.core.sensors` owns non-camera 3D environment and chassis physics (`QuestNavSim`, `Lidar3dSim`, `FrictionCircleSlipModel`, `DynamicWeightTransferModel`, `TerrainBumpHeightmap`).
- Camera and AprilTag simulation lives exclusively in `YALL` (`yall.sim.VisionSim`); do not re-add camera simulators here.
- `yacsim.core.ballistics` owns RK4 drag/Magnus/spin-decay physics, `RobustShotSelector`, `ConstantRpmKickerTrimModel`, and `BallisticCalibrationFitter`.

## Git and PRs

- One feature per branch and PR; squash-merge into `main`.
- Zero em-dashes in documentation; follow `yams-docs-review` conventions (`SystemCore`, `first.robot`, GitBook steppers with `**Check it:**`).
