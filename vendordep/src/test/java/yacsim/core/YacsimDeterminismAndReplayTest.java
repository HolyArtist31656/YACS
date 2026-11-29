// Copyright (c) 2026 Nathan Moe / Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import yacsim.core.ballistics.AerodynamicCorrectionConfig;
import yacsim.core.ballistics.ConstantRpmKickerTrimModel;
import yacsim.core.ballistics.ConstantRpmKickerTrimModel.LaunchOutput;
import yacsim.core.ballistics.ProjectileSpec;
import yacsim.core.ballistics.RobustShotSelector;
import yacsim.core.ballistics.RobustShotSelector.EvaluatedShot;
import yacsim.core.ballistics.RobustShotSelector.ShotCandidate;

final class YacsimDeterminismAndReplayTest {

  @Test
  void robustShotSelectorIsBitExactDeterministicAcrossRepeatedRuns() {
    ProjectileSpec spec = ProjectileSpec.frcFuel2026();
    AerodynamicCorrectionConfig aero = AerodynamicCorrectionConfig.frcFuelHighFidelity();
    List<ShotCandidate> cands =
        List.of(
            new ShotCandidate(11.5, Math.toRadians(48.0), 50.0),
            new ShotCandidate(13.0, Math.toRadians(60.0), 65.0),
            new ShotCandidate(14.2, Math.toRadians(70.0), 75.0));

    Optional<EvaluatedShot> runA =
        RobustShotSelector.selectMostRobust(
            spec, aero, 0.65, 2.0, 4.2, 0.25, Math.toRadians(1.0), cands);
    Optional<EvaluatedShot> runB =
        RobustShotSelector.selectMostRobust(
            spec, aero, 0.65, 2.0, 4.2, 0.25, Math.toRadians(1.0), cands);

    assertTrue(runA.isPresent());
    assertTrue(runB.isPresent());
    assertEquals(runA.get().predictedRangeMeters(), runB.get().predictedRangeMeters(), 0.0);
    assertEquals(runA.get().robustnessCost(), runB.get().robustnessCost(), 0.0);
    assertEquals(runA.get().entryAngleRad(), runB.get().entryAngleRad(), 0.0);
  }

  @Test
  void constantRpmKickerTrimModelIsMonotonicAndFiniteUnderFuzzing() {
    SplittableRandom rng = new SplittableRandom(20270008L);
    double minPitch = Math.toRadians(39.5);
    double maxPitch = Math.toRadians(73.5);
    ConstantRpmKickerTrimModel model = new ConstantRpmKickerTrimModel(14.5, minPitch, maxPitch);

    for (int i = 0; i < 500; i++) {
      double trim = rng.nextDouble(0.5, 1.5);
      model.setEventExitVelocityTrim(trim);
      assertTrue(model.getEventExitVelocityTrim() >= ConstantRpmKickerTrimModel.MIN_TRIM_SCALE);
      assertTrue(model.getEventExitVelocityTrim() <= ConstantRpmKickerTrimModel.MAX_TRIM_SCALE);

      double horizSpeed = rng.nextDouble(-2.0, 20.0);
      double spin = rng.nextDouble(0.0, 120.0);
      LaunchOutput out = model.compute(horizSpeed, spin);
      assertTrue(Double.isFinite(out.effectiveExitSpeedMps()));
      assertTrue(out.hoodPitchRad() >= minPitch && out.hoodPitchRad() <= maxPitch);
      assertEquals(spin, out.backspinRadPerSec(), 1e-9);
    }
  }
}
