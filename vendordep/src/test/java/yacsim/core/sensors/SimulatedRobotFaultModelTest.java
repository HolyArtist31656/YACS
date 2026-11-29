// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.sensors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class SimulatedRobotFaultModelTest {

  @Test
  void coastsToRestDuringFaultAndResumesAfterRecovery() {
    SimulatedRobotFaultModel model =
        new SimulatedRobotFaultModel(new Pose2d(2.0, 3.0, new Rotation2d()), 1.0, 5.0, 4.0);

    for (int i = 0; i <= 50; i++) {
      model.step(i * 0.02, 2.0, 0.0, 0.0);
    }
    assertTrue(model.isFaultActive());

    for (int i = 51; i <= 150; i++) {
      model.step(i * 0.02, 2.0, 0.0, 0.0);
    }
    assertEquals(0.0, model.currentSpeedMps(), 1e-9);
    Pose2d stoppedPose = model.currentPose();
    model.step(4.0, 2.0, 0.0, 0.0);
    assertEquals(stoppedPose.getX(), model.currentPose().getX(), 1e-9);

    model.step(5.02, 2.0, 0.0, 0.0);
    assertFalse(model.isFaultActive());
    assertEquals(2.0, model.currentSpeedMps(), 1e-9);
  }
}
