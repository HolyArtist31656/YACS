// Copyright (c) 2026 Nathan Moe / Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.ballistics.AerodynamicCorrectionConfig;
import yacsim.core.ballistics.BallisticCalibrationFitter;
import yacsim.core.ballistics.BallisticCalibrationFitter.CalibrationResult;
import yacsim.core.ballistics.BallisticCalibrationFitter.CalibrationShot;
import yacsim.core.ballistics.ProjectilePhysicsSim;
import yacsim.core.ballistics.ProjectileSpec;
import yacsim.core.physics.DynamicWeightTransferModel;
import yacsim.core.physics.DynamicWeightTransferModel.CornerLoads;
import yacsim.core.sensors.FrictionCircleSlipModel;
import yacsim.core.sensors.SensorFaultConfig;

final class MathPhysicsAuditHardeningTest {

  @Test
  void weightTransferFollowsWpilibNwuPitchAndRollSigns() {
    DynamicWeightTransferModel model = new DynamicWeightTransferModel(0.60, 0.60);
    Translation3d cg = new Translation3d(0.0, 0.0, 0.40);

    // Positive pitch in WPILib NWU (+Y left) is nose DOWN -> front wheels gain normal load.
    CornerLoads noseDown = model.compute(60.0, cg, 0.0, 0.0, Math.toRadians(15.0), 0.0);
    assertTrue(
        noseDown.frontLeftNewtons() > noseDown.backLeftNewtons(),
        "Nose-down pitch (+pitch in NWU) must shift load onto the front wheels");

    // Positive roll in WPILib NWU (+X forward) drops right side (-Y) -> right wheels gain load.
    CornerLoads rightDown = model.compute(60.0, cg, 0.0, 0.0, 0.0, Math.toRadians(15.0));
    assertTrue(
        rightDown.frontRightNewtons() > rightDown.frontLeftNewtons(),
        "Right-down roll (+roll in NWU) must shift load onto the right wheels");
  }

  @Test
  void calibrationFitterReturnsNaNValidationMetricsWhenValidationFractionIsZero() {
    ProjectileSpec spec = ProjectileSpec.rebuiltFuel();
    AerodynamicCorrectionConfig aero = AerodynamicCorrectionConfig.rebuiltDefault();
    List<CalibrationShot> shots =
        List.of(
            new CalibrationShot(12.0, Math.toRadians(55.0), 60.0, 4.2, Math.toRadians(42.0), 1.0),
            new CalibrationShot(13.5, Math.toRadians(50.0), 65.0, 5.4, Math.toRadians(39.0), 1.0));

    CalibrationResult result =
        BallisticCalibrationFitter.fit(spec, aero, 0.65, 2.1, shots, 0.0, 2027L);
    assertEquals(0, result.validationCount());
    assertTrue(Double.isNaN(result.validationRangeRmseMeters()));
    assertTrue(Double.isNaN(result.validationEntryAngleRmseDeg()));
  }

  @Test
  void frictionCircleUsesTrapezoidalDisplacementUnderConstantAcceleration() {
    SensorFaultConfig cfg = SensorFaultConfig.defaults();
    FrictionCircleSlipModel model =
        new FrictionCircleSlipModel(cfg, new Pose2d(0.0, 0.0, new Rotation2d()));
    FrictionCircleSlipModel.SlipStepResult step = model.step(0.02, 1.0, 0.0, 0.0);
    // Starting from rest to 1.0 m/s over 0.02 s -> exact trapezoidal displacement is 0.01 m.
    assertEquals(0.01, step.truthPose2d().getX(), 1e-6);
  }

  @Test
  void rk4SubstepConvergenceHoldsWithSpinDecayEnabled() {
    ProjectileSpec spec = ProjectileSpec.rebuiltFuel();
    AerodynamicCorrectionConfig coarse =
        new AerodynamicCorrectionConfig(true, true, 0.5, 0.4, 0.002);
    AerodynamicCorrectionConfig fine =
        new AerodynamicCorrectionConfig(true, true, 0.5, 0.4, 0.001);

    ProjectilePhysicsSim simCoarse = new ProjectilePhysicsSim().withAerodynamicCorrections(coarse);
    ProjectilePhysicsSim simFine = new ProjectilePhysicsSim().withAerodynamicCorrections(fine);
    Translation3d p0 = new Translation3d(0.0, 0.0, 0.7);
    Translation3d v0 = new Translation3d(9.0, 0.0, 8.5);
    Translation3d w0 = new Translation3d(0.0, -70.0, 0.0);

    simCoarse.launch(spec, p0, v0, w0);
    simFine.launch(spec, p0, v0, w0);
    for (int i = 0; i < 40; i++) {
      simCoarse.step(0.02);
      simFine.step(0.02);
    }
    Translation3d posCoarse = simCoarse.getProjectiles().get(0).positionMeters();
    Translation3d posFine = simFine.getProjectiles().get(0).positionMeters();
    assertTrue(posCoarse.getDistance(posFine) < 1e-3);
  }
}
