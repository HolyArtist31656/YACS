// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.advantagescope;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Helper for publishing articulated {@link Pose3d} component arrays matched to custom
 * AdvantageScope {@code Robot_*\/config.json} assets (preventing component-count mismatches such as
 * binding a 10-element default rig array to a 4-component custom robot asset).
 */
public final class AdvantageScopeComponentBridge {
  private AdvantageScopeComponentBridge() {}

  /**
   * Formats a fixed-length {@link Pose3d} array matching {@code expectedComponentCount} from a
   * custom AdvantageScope {@code config.json}. Truncates excess poses and pads missing entries with
   * identity {@link Pose3d} instances.
   */
  public static Pose3d[] buildComponentPoses(int expectedComponentCount, List<Pose3d> poses) {
    if (expectedComponentCount <= 0) {
      throw new IllegalArgumentException("expectedComponentCount must be positive");
    }
    Objects.requireNonNull(poses, "poses must not be null");
    Pose3d[] out = new Pose3d[expectedComponentCount];
    for (int i = 0; i < expectedComponentCount; i++) {
      Pose3d p = i < poses.size() ? poses.get(i) : null;
      out[i] = p != null ? p : new Pose3d();
    }
    return out;
  }

  /**
   * Computes the inverse resting {@link Pose3d} for an AdvantageScope {@code config.json} component
   * defined by a {@code zeroedPosition [x, y, z]} and a Y-axis {@code zeroedPitchDeg} offset.
   */
  public static Pose3d restingPoseFromZeroed(
      double zeroedX, double zeroedY, double zeroedZ, double zeroedPitchDeg) {
    double rad = Math.toRadians(-zeroedPitchDeg);
    double c = Math.cos(rad);
    double s = Math.sin(rad);
    double rx = -(zeroedX * c + zeroedZ * s);
    double rz = -(-zeroedX * s + zeroedZ * c);
    return new Pose3d(new Translation3d(rx, -zeroedY, rz), new Rotation3d(0.0, rad, 0.0));
  }
}
