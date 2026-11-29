// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Translation3d;

/**
 * Aggregates {@link CadMassProperties} across chassis and mechanism components using the
 * parallel-axis theorem to extract canonical SI mass, yaw MOI ({@code I_zz}), and center-of-mass
 * properties for seeding YAPL, PathPlanner, and Choreo robot physical specs from CAD.
 */
public final class CadPhysicalSpecExtractor {

  /** Immutable aggregate robot mass properties computed from CAD subassemblies. */
  public record ExtractedRobotMassSpec(
      double totalMassKg, double yawMoiKgM2, Translation3d compositeCenterOfMassMeters) {}

  private CadPhysicalSpecExtractor() {}

  /**
   * Combines a list of component {@link CadMassProperties} about the robot origin using the
   * parallel-axis theorem ({@code I_zz_total = sum(I_zz_i + m_i * (dx_i^2 + dy_i^2))}).
   *
   * @param components non-empty list of CAD mass property records
   * @return composite mass, yaw MOI about composite CoM, and composite CoM in meters
   */
  public static ExtractedRobotMassSpec combine(List<CadMassProperties> components) {
    Objects.requireNonNull(components, "components must not be null");
    if (components.isEmpty()) {
      throw new IllegalArgumentException("components must not be empty");
    }

    double totalMass = 0.0;
    double weightedX = 0.0;
    double weightedY = 0.0;
    double weightedZ = 0.0;

    for (CadMassProperties c : components) {
      Objects.requireNonNull(c, "component must not be null");
      double m = c.massKilograms();
      if (!Double.isFinite(m) || m <= 0.0) {
        throw new IllegalArgumentException("Component mass must be finite and > 0");
      }
      totalMass += m;
      Translation3d com = c.centerOfMassMeters();
      weightedX += m * com.getX();
      weightedY += m * com.getY();
      weightedZ += m * com.getZ();
    }

    Translation3d compositeCom =
        new Translation3d(weightedX / totalMass, weightedY / totalMass, weightedZ / totalMass);

    double totalIzz = 0.0;
    for (CadMassProperties c : components) {
      double dx = c.centerOfMassMeters().getX() - compositeCom.getX();
      double dy = c.centerOfMassMeters().getY() - compositeCom.getY();
      totalIzz += c.izzKgM2() + c.massKilograms() * (dx * dx + dy * dy);
    }
    return new ExtractedRobotMassSpec(totalMass, totalIzz, compositeCom);
  }
}
