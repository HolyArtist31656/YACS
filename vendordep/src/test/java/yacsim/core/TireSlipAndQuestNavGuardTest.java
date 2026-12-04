// Copyright (c) 2026 Nathan Moe / Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import yacsim.core.physics.TireSlipCurveModel;
import yacsim.core.physics.TireSlipCurveModel.TireConfig;
import yacsim.core.physics.TireSlipCurveModel.TreadPreset;
import yacsim.core.sensors.QuestNavSim;
import yacsim.core.sensors.SensorFaultConfig;

class TireSlipAndQuestNavGuardTest {

  @Test
  void tireSlipCurveRisesMonotonicallyToPeakWithoutFlatToppingOrZeroGripSignFlip() {
    TireSlipCurveModel nitrile = new TireSlipCurveModel(TreadPreset.NITRILE_CARPET);
    double muLow = nitrile.frictionCoefficient(0.02);
    double muMid = nitrile.frictionCoefficient(0.06);
    double muPeak = nitrile.frictionCoefficient(0.12);
    assertTrue(muLow < muMid && muMid < muPeak, "Pre-peak Pacejka curve must rise smoothly");
    assertEquals(1.25, muPeak, 1e-6);

    TireSlipCurveModel highC = new TireSlipCurveModel(new TireConfig(1.25, 0.9, 0.12, 10.0, 2.2));
    assertTrue(
        highC.frictionCoefficient(0.06) > 0.5, "High shapeC must not flip denominator negative");
  }

  @Test
  void questNavSimIgnoresNonFiniteTimestampWithoutPoisoningState() {
    QuestNavSim sim = new QuestNavSim(SensorFaultConfig.realistic2027());
    sim.step(0.02, new Pose3d());
    sim.step(Double.NaN, new Pose3d());
    var next = sim.step(0.04, new Pose3d());
    assertTrue(next.isPresent());
    assertTrue(next.get().trackingValid());
  }
}
