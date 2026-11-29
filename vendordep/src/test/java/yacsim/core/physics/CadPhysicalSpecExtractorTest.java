// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation3d;

class CadPhysicalSpecExtractorTest {

  @Test
  void parallelAxisTheoremComputesExactCompositeMassAndYawMoi() {
    CadMassProperties chassis =
        new CadMassProperties(0.05, 40.0, new Translation3d(0.0, 0.0, 0.15), 2.0, 2.0, 3.5);
    CadMassProperties battery =
        new CadMassProperties(0.005, 10.0, new Translation3d(0.5, 0.0, 0.10), 0.1, 0.1, 0.1);

    CadPhysicalSpecExtractor.ExtractedRobotMassSpec combined =
        CadPhysicalSpecExtractor.combine(List.of(chassis, battery));

    assertEquals(50.0, combined.totalMassKg(), 1e-9);
    assertEquals(0.10, combined.compositeCenterOfMassMeters().getX(), 1e-9);
    // I_zz = (3.5 + 40*(0.1^2)) + (0.1 + 10*(0.4^2)) = 3.9 + 1.7 = 5.6 kg*m^2
    assertEquals(5.6, combined.yawMoiKgM2(), 1e-9);
  }
}
