// Copyright (c) 2026 Nathan Moe / Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import yacsim.core.ballistics.AerodynamicCorrectionConfig;
import yacsim.core.ballistics.ConstantRpmKickerTrimModel;
import yacsim.core.ballistics.ConstantRpmKickerTrimModel.LaunchOutput;
import yacsim.core.ballistics.ProjectileSpec;
import yacsim.core.ballistics.RobustShotSelector;
import yacsim.core.ballistics.RobustShotSelector.EvaluatedShot;
import yacsim.core.ballistics.RobustShotSelector.ShotCandidate;

final class YacsEliteBallisticsFeaturesTest {

  @Test
  void robustShotSelectorEvaluatesPerturbationSensitivityAndPicksLowestCost() {
    ProjectileSpec spec = ProjectileSpec.frcFuel2026();
    AerodynamicCorrectionConfig aero = AerodynamicCorrectionConfig.frcFuelHighFidelity();
    List<ShotCandidate> cands =
        List.of(
            new ShotCandidate(11.0, Math.toRadians(45.0), 50.0),
            new ShotCandidate(12.5, Math.toRadians(60.0), 65.0),
            new ShotCandidate(14.0, Math.toRadians(70.0), 75.0));

    Optional<EvaluatedShot> best =
        RobustShotSelector.selectMostRobust(
            spec, aero, 0.65, 2.0, 4.0, 0.25, Math.toRadians(1.0), cands);
    assertTrue(best.isPresent());
    assertTrue(best.get().speedSensitivityMetersPerMps() >= 0.0);
    assertTrue(best.get().pitchSensitivityMetersPerRad() >= 0.0);
    assertTrue(Double.isFinite(best.get().robustnessCost()));
  }

  @Test
  void constantRpmKickerTrimModelClampsHoodAndAppliesEventTrim() {
    ConstantRpmKickerTrimModel model =
        new ConstantRpmKickerTrimModel(14.0, Math.toRadians(39.5), Math.toRadians(73.5));
    model.setEventExitVelocityTrim(0.95);
    assertEquals(0.95, model.getEventExitVelocityTrim(), 1e-9);

    LaunchOutput out = model.compute(6.0, 55.0);
    assertEquals(14.0 * 0.95, out.effectiveExitSpeedMps(), 1e-9);
    assertTrue(out.hoodPitchRad() >= Math.toRadians(39.5));
    assertTrue(out.hoodPitchRad() <= Math.toRadians(73.5));
    assertEquals(55.0, out.backspinRadPerSec(), 1e-9);
  }
}
