// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.advantagescope;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation3d;

/** Checks that the resting pose undoes the zeroed position and pitch of a component. */
class ComponentRestingPosePropertyTest {
  private static final long SEED = 0x41535059_2027L;

  /**
   * AdvantageScope turns each point of the model by the zeroed pitch, then moves it by the zeroed
   * position. The resting pose must bring the point back.
   */
  @Test
  void theRestingPoseBringsEveryPointBack() {
    SplittableRandom random = new SplittableRandom(SEED);
    for (int trial = 0; trial < 1000; trial++) {
      double zeroedX = random.nextDouble(-0.6, 0.6);
      double zeroedY = random.nextDouble(-0.6, 0.6);
      double zeroedZ = random.nextDouble(-0.6, 1.2);
      double pitchDeg = random.nextDouble(-180.0, 180.0);
      Pose3d resting =
          AdvantageScopeComponentBridge.restingPoseFromZeroed(zeroedX, zeroedY, zeroedZ, pitchDeg);

      double px = random.nextDouble(-1.0, 1.0);
      double py = random.nextDouble(-1.0, 1.0);
      double pz = random.nextDouble(-1.0, 1.0);
      double cos = Math.cos(pitchDeg * Math.PI / 180.0);
      double sin = Math.sin(pitchDeg * Math.PI / 180.0);
      Translation3d zeroed =
          new Translation3d(
              px * cos + pz * sin + zeroedX, py + zeroedY, -px * sin + pz * cos + zeroedZ);

      Translation3d back = zeroed.rotateBy(resting.getRotation()).plus(resting.getTranslation());
      String label = "trial " + trial + ": pitch " + pitchDeg;
      assertEquals(px, back.getX(), 1e-9, label);
      assertEquals(py, back.getY(), 1e-9, label);
      assertEquals(pz, back.getZ(), 1e-9, label);
    }
  }
}
