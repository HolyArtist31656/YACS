// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Translation3d;

/**
 * Aggregates {@link CadMassProperties} across chassis and mechanism components using the
 * parallel-axis theorem to extract standard SI mass, yaw MOI ({@code I_zz}), and center-of-mass
 * properties for seeding YAPL, YAPS (MuJoCo 4.1.0), PathPlanner, and Choreo physical specs.
 */
public final class CadPhysicalSpecExtractor {

  private static final double TRIANGLE_TOLERANCE_KG_M2 = 1e-9;

  /** Immutable aggregate robot mass properties computed from CAD subassemblies. */
  public record ExtractedRobotMassSpec(
      double totalMassKg, double yawMoiKgM2, Translation3d compositeCenterOfMassMeters) {}

  private CadPhysicalSpecExtractor() {}

  /**
   * Validates that principal moments of inertia satisfy physical positivity and the rigid-body
   * triangle inequalities ({@code I_xx + I_yy >= I_zz}, {@code I_yy + I_zz >= I_xx}, {@code
   * I_zz + I_xx >= I_yy}) required by MuJoCo 4.1.0 and 3D rigid-body integrators.
   *
   * @param ixxKgM2 principal moment about X in kg*m^2
   * @param iyyKgM2 principal moment about Y in kg*m^2
   * @param izzKgM2 principal moment about Z in kg*m^2
   * @throws IllegalArgumentException if any moment is non-finite, non-positive, or violates the
   *     triangle inequality
   */
  public static void validatePrincipalMoments(
      double ixxKgM2, double iyyKgM2, double izzKgM2) {
    validateInertiaTensor(ixxKgM2, iyyKgM2, izzKgM2, 0.0, 0.0, 0.0);
  }

  /**
   * Validates that a symmetric 3x3 CAD inertia tensor is finite, positive-definite (Sylvester's
   * criterion), and satisfies all three rigid-body triangle inequalities.
   *
   * @param ixxKgM2 I_xx diagonal moment in kg*m^2
   * @param iyyKgM2 I_yy diagonal moment in kg*m^2
   * @param izzKgM2 I_zz diagonal moment in kg*m^2
   * @param ixyKgM2 I_xy off-diagonal product of inertia in kg*m^2
   * @param ixzKgM2 I_xz off-diagonal product of inertia in kg*m^2
   * @param iyzKgM2 I_yz off-diagonal product of inertia in kg*m^2
   * @throws IllegalArgumentException if the inertia tensor is physically unrealizable
   */
  public static void validateInertiaTensor(
      double ixxKgM2,
      double iyyKgM2,
      double izzKgM2,
      double ixyKgM2,
      double ixzKgM2,
      double iyzKgM2) {
    if (!Double.isFinite(ixxKgM2)
        || !Double.isFinite(iyyKgM2)
        || !Double.isFinite(izzKgM2)
        || !Double.isFinite(ixyKgM2)
        || !Double.isFinite(ixzKgM2)
        || !Double.isFinite(iyzKgM2)) {
      throw new IllegalArgumentException("Inertia tensor entries must be finite");
    }
    if (ixxKgM2 <= 0.0 || iyyKgM2 <= 0.0 || izzKgM2 <= 0.0) {
      throw new IllegalArgumentException("Principal inertia moments must be strictly positive");
    }
    if (ixxKgM2 + iyyKgM2 + TRIANGLE_TOLERANCE_KG_M2 < izzKgM2
        || iyyKgM2 + izzKgM2 + TRIANGLE_TOLERANCE_KG_M2 < ixxKgM2
        || izzKgM2 + ixxKgM2 + TRIANGLE_TOLERANCE_KG_M2 < iyyKgM2) {
      throw new IllegalArgumentException(
          String.format(
              "CAD inertia violates rigid-body triangle inequality: Ixx=%.4f, Iyy=%.4f, Izz=%.4f",
              ixxKgM2, iyyKgM2, izzKgM2));
    }
    double det2 = ixxKgM2 * iyyKgM2 - ixyKgM2 * ixyKgM2;
    double det3 =
        ixxKgM2 * (iyyKgM2 * izzKgM2 - iyzKgM2 * iyzKgM2)
            - ixyKgM2 * (ixyKgM2 * izzKgM2 - iyzKgM2 * ixzKgM2)
            + ixzKgM2 * (ixyKgM2 * iyzKgM2 - iyyKgM2 * ixzKgM2);
    if (det2 <= 0.0 || det3 <= 0.0) {
      throw new IllegalArgumentException(
          "CAD inertia tensor must be strictly positive-definite (Sylvester criterion failed)");
    }
  }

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
      if (!Double.isFinite(c.izzKgM2()) || c.izzKgM2() <= 0.0) {
        throw new IllegalArgumentException("Component yaw MOI must be finite and > 0");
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
