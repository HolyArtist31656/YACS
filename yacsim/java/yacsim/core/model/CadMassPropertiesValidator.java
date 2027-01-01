// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.model;

import java.util.Arrays;
import java.util.Objects;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.physics.BoundingBox3d;
import yacsim.core.physics.CadMassProperties;

/**
 * Fail-fast checks for CAD mass properties before they reach a physics integrator.
 *
 * <p>Every method either returns normally or throws at once:
 *
 * <ul>
 *   <li>{@link IllegalArgumentException} for a value that no real rigid body can have.
 *   <li>{@link NullPointerException} for a missing argument.
 * </ul>
 *
 * <p>The checks are:
 *
 * <ul>
 *   <li>Mass is finite and strictly positive.
 *   <li>The center of mass is finite and inside a bounding box (boundary included).
 *   <li>Principal moments are finite, strictly positive and satisfy the rigid-body triangle
 *       inequality {@code Ixx + Iyy >= Izz}, {@code Iyy + Izz >= Ixx}, {@code Izz + Ixx >= Iyy}.
 *   <li>A full 3x3 inertia tensor is finite, symmetric and positive-definite, and its principal
 *       moments (eigenvalues) satisfy the triangle inequality.
 * </ul>
 *
 * <p>Comparisons use {@link #RELATIVE_TOLERANCE} so that CAD rounding on a thin plate (where
 * {@code Ixx + Iyy == Izz} exactly) does not cause a false rejection.
 */
public final class CadMassPropertiesValidator {

  /**
   * Relative tolerance for the triangle inequality (scaled by {@code Ixx + Iyy + Izz}) and for the
   * tensor symmetry check (scaled by the largest absolute tensor entry).
   */
  public static final double RELATIVE_TOLERANCE = 1e-9;

  /** Absolute tolerance in meters for the center-of-mass bounding box check. */
  public static final double COM_BOUNDS_TOLERANCE_METERS = 1e-9;

  private static final String[] AXES = {"x", "y", "z"};

  private CadMassPropertiesValidator() {}

  /**
   * Checks every scalar field of a {@link CadMassProperties} record: mass, center of mass and
   * principal moments.
   *
   * @param properties Mass properties to check.
   * @return The same {@code properties}, for chaining.
   * @throws NullPointerException if {@code properties} or its center of mass is {@code null}.
   * @throws IllegalArgumentException if any value is physically impossible.
   */
  public static CadMassProperties validate(CadMassProperties properties) {
    Objects.requireNonNull(properties, "properties");
    requirePositiveFiniteMass(properties.massKilograms());
    requireFiniteCenterOfMass(properties.centerOfMassMeters());
    requirePrincipalTriangleInequality(
        properties.ixxKgM2(), properties.iyyKgM2(), properties.izzKgM2());
    return properties;
  }

  /**
   * Checks a {@link CadMassProperties} record like {@link #validate(CadMassProperties)} and also
   * requires the center of mass to lie inside {@code centerOfMassBounds}.
   *
   * @param properties Mass properties to check.
   * @param centerOfMassBounds Box in the same frame as {@link
   *     CadMassProperties#centerOfMassMeters()}, usually the part's mesh bounds in meters.
   * @return The same {@code properties}, for chaining.
   * @throws NullPointerException if any argument or the center of mass is {@code null}.
   * @throws IllegalArgumentException if any value is physically impossible or the center of mass
   *     is outside the box.
   */
  public static CadMassProperties validate(
      CadMassProperties properties, BoundingBox3d centerOfMassBounds) {
    validate(properties);
    requireCenterOfMassWithin(properties.centerOfMassMeters(), centerOfMassBounds);
    return properties;
  }

  /**
   * Requires a finite, strictly positive mass.
   *
   * @param massKilograms Mass in kilograms.
   * @return {@code massKilograms}, for chaining.
   * @throws IllegalArgumentException if the mass is NaN, infinite, zero or negative.
   */
  public static double requirePositiveFiniteMass(double massKilograms) {
    if (!Double.isFinite(massKilograms) || massKilograms <= 0.0) {
      throw new IllegalArgumentException(
          "Mass must be finite and strictly positive, got " + massKilograms + " kg");
    }
    return massKilograms;
  }

  /**
   * Requires every center-of-mass coordinate to be finite.
   *
   * @param centerOfMassMeters Center of mass in meters.
   * @return {@code centerOfMassMeters}, for chaining.
   * @throws NullPointerException if {@code centerOfMassMeters} is {@code null}.
   * @throws IllegalArgumentException if any coordinate is NaN or infinite.
   */
  public static Translation3d requireFiniteCenterOfMass(Translation3d centerOfMassMeters) {
    Objects.requireNonNull(centerOfMassMeters, "centerOfMassMeters");
    double[] c = {centerOfMassMeters.getX(), centerOfMassMeters.getY(), centerOfMassMeters.getZ()};
    for (int i = 0; i < 3; i++) {
      if (!Double.isFinite(c[i])) {
        throw new IllegalArgumentException(
            "Center of mass " + AXES[i] + " must be finite, got " + c[i] + " m");
      }
    }
    return centerOfMassMeters;
  }

  /**
   * Requires a finite center of mass inside {@code bounds}. Points on the boundary, or within
   * {@link #COM_BOUNDS_TOLERANCE_METERS} of it, are accepted.
   *
   * @param centerOfMassMeters Center of mass in meters.
   * @param bounds Allowed region in the same frame, in meters.
   * @return {@code centerOfMassMeters}, for chaining.
   * @throws NullPointerException if any argument is {@code null}.
   * @throws IllegalArgumentException if a coordinate is not finite or lies outside {@code bounds}.
   */
  public static Translation3d requireCenterOfMassWithin(
      Translation3d centerOfMassMeters, BoundingBox3d bounds) {
    requireFiniteCenterOfMass(centerOfMassMeters);
    Objects.requireNonNull(bounds, "bounds");
    double[] c = {centerOfMassMeters.getX(), centerOfMassMeters.getY(), centerOfMassMeters.getZ()};
    double[] min = {bounds.minX(), bounds.minY(), bounds.minZ()};
    double[] max = {bounds.maxX(), bounds.maxY(), bounds.maxZ()};
    for (int i = 0; i < 3; i++) {
      if (c[i] < min[i] - COM_BOUNDS_TOLERANCE_METERS
          || c[i] > max[i] + COM_BOUNDS_TOLERANCE_METERS) {
        throw new IllegalArgumentException(
            String.format(
                "Center of mass %s=%.9g m is outside bounds [%.9g, %.9g] m",
                AXES[i], c[i], min[i], max[i]));
      }
    }
    return centerOfMassMeters;
  }

  /**
   * Requires finite, strictly positive principal moments that satisfy all three rigid-body
   * triangle inequalities ({@code Ixx + Iyy >= Izz}, {@code Iyy + Izz >= Ixx}, {@code Izz + Ixx
   * >= Iyy}) within {@link #RELATIVE_TOLERANCE} of {@code Ixx + Iyy + Izz}.
   *
   * @param ixxKgM2 Principal moment about X through the center of mass in kg*m^2.
   * @param iyyKgM2 Principal moment about Y through the center of mass in kg*m^2.
   * @param izzKgM2 Principal moment about Z through the center of mass in kg*m^2.
   * @throws IllegalArgumentException if a moment is not finite, not positive, or an inequality
   *     fails.
   */
  public static void requirePrincipalTriangleInequality(
      double ixxKgM2, double iyyKgM2, double izzKgM2) {
    requirePositiveFiniteMoment("Ixx", ixxKgM2);
    requirePositiveFiniteMoment("Iyy", iyyKgM2);
    requirePositiveFiniteMoment("Izz", izzKgM2);
    double tolerance = RELATIVE_TOLERANCE * (ixxKgM2 + iyyKgM2 + izzKgM2);
    requireTriangleLeg("Ixx + Iyy >= Izz", ixxKgM2 + iyyKgM2, izzKgM2, tolerance);
    requireTriangleLeg("Iyy + Izz >= Ixx", iyyKgM2 + izzKgM2, ixxKgM2, tolerance);
    requireTriangleLeg("Izz + Ixx >= Iyy", izzKgM2 + ixxKgM2, iyyKgM2, tolerance);
  }

  /**
   * Requires a full 3x3 inertia tensor about the center of mass to be finite, symmetric ({@code
   * I[i][j] == I[j][i]} within {@link #RELATIVE_TOLERANCE}), positive-definite, and to have
   * principal moments that satisfy the rigid-body triangle inequality.
   *
   * <p>The diagonal of a tensor can pass the triangle inequality while its principal moments fail
   * it, so the check runs on the eigenvalues, not on the diagonal.
   *
   * @param tensorKgM2 Row-major 3x3 inertia tensor in kg*m^2. It is not modified.
   * @return Principal moments in kg*m^2, sorted in ascending order (a new array).
   * @throws NullPointerException if {@code tensorKgM2} or one of its rows is {@code null}.
   * @throws IllegalArgumentException if the tensor is not 3x3, not finite, not symmetric, not
   *     positive-definite, or its principal moments fail the triangle inequality.
   */
  public static double[] requireSymmetricInertiaTensor(double[][] tensorKgM2) {
    Objects.requireNonNull(tensorKgM2, "tensorKgM2");
    if (tensorKgM2.length != 3) {
      throw new IllegalArgumentException(
          "Inertia tensor must have 3 rows, got " + tensorKgM2.length);
    }
    double maxAbs = 0.0;
    for (int i = 0; i < 3; i++) {
      double[] row = Objects.requireNonNull(tensorKgM2[i], "tensorKgM2 row " + i);
      if (row.length != 3) {
        throw new IllegalArgumentException(
            "Inertia tensor row " + i + " must have 3 columns, got " + row.length);
      }
      for (int j = 0; j < 3; j++) {
        if (!Double.isFinite(row[j])) {
          throw new IllegalArgumentException(
              "Inertia tensor entry [" + i + "][" + j + "] must be finite, got " + row[j]);
        }
        maxAbs = Math.max(maxAbs, Math.abs(row[j]));
      }
    }

    double symmetryTolerance = RELATIVE_TOLERANCE * maxAbs;
    for (int i = 0; i < 3; i++) {
      for (int j = i + 1; j < 3; j++) {
        double upper = tensorKgM2[i][j];
        double lower = tensorKgM2[j][i];
        if (Math.abs(upper - lower) > symmetryTolerance) {
          throw new IllegalArgumentException(
              String.format(
                  "Inertia tensor must be symmetric: [%d][%d]=%.9g but [%d][%d]=%.9g",
                  i, j, upper, j, i, lower));
        }
      }
    }

    for (int i = 0; i < 3; i++) {
      if (tensorKgM2[i][i] <= 0.0) {
        throw new IllegalArgumentException(
            "Inertia tensor diagonal [" + i + "][" + i + "] must be strictly positive, got "
                + tensorKgM2[i][i]);
      }
    }

    double[] principal = symmetricEigenvalues(tensorKgM2);
    if (principal[0] <= 0.0) {
      throw new IllegalArgumentException(
          String.format(
              "Inertia tensor must be positive-definite, smallest principal moment is %.9g kg*m^2",
              principal[0]));
    }
    double tolerance = RELATIVE_TOLERANCE * (principal[0] + principal[1] + principal[2]);
    if (principal[0] + principal[1] + tolerance < principal[2]) {
      throw new IllegalArgumentException(
          String.format(
              "Principal moments violate the rigid-body triangle inequality: "
                  + "%.9g + %.9g < %.9g kg*m^2",
              principal[0], principal[1], principal[2]));
    }
    return principal;
  }

  private static void requirePositiveFiniteMoment(String name, double valueKgM2) {
    if (!Double.isFinite(valueKgM2) || valueKgM2 <= 0.0) {
      throw new IllegalArgumentException(
          name + " must be finite and strictly positive, got " + valueKgM2 + " kg*m^2");
    }
  }

  private static void requireTriangleLeg(
      String inequality, double sumKgM2, double oppositeKgM2, double toleranceKgM2) {
    if (sumKgM2 + toleranceKgM2 < oppositeKgM2) {
      throw new IllegalArgumentException(
          String.format(
              "Principal moments violate the rigid-body triangle inequality %s: %.9g < %.9g kg*m^2",
              inequality, sumKgM2, oppositeKgM2));
    }
  }

  /**
   * Closed-form eigenvalues of a real symmetric 3x3 matrix (Smith, 1961), using the average of
   * each off-diagonal pair.
   *
   * @return Eigenvalues sorted in ascending order.
   */
  private static double[] symmetricEigenvalues(double[][] a) {
    double a00 = a[0][0];
    double a11 = a[1][1];
    double a22 = a[2][2];
    double a01 = 0.5 * (a[0][1] + a[1][0]);
    double a02 = 0.5 * (a[0][2] + a[2][0]);
    double a12 = 0.5 * (a[1][2] + a[2][1]);

    double p1 = a01 * a01 + a02 * a02 + a12 * a12;
    if (p1 == 0.0) {
      double[] diagonal = {a00, a11, a22};
      Arrays.sort(diagonal);
      return diagonal;
    }

    double q = (a00 + a11 + a22) / 3.0;
    double b00 = a00 - q;
    double b11 = a11 - q;
    double b22 = a22 - q;
    double p2 = b00 * b00 + b11 * b11 + b22 * b22 + 2.0 * p1;
    double p = Math.sqrt(p2 / 6.0);

    // det((A - qI) / p) / 2, clamped to [-1, 1] against rounding.
    double detB =
        b00 * (b11 * b22 - a12 * a12) - a01 * (a01 * b22 - a12 * a02) + a02 * (a01 * a12 - b11 * a02);
    double r = detB / (2.0 * p * p * p);
    double phi;
    if (r <= -1.0) {
      phi = Math.PI / 3.0;
    } else if (r >= 1.0) {
      phi = 0.0;
    } else {
      phi = Math.acos(r) / 3.0;
    }

    double largest = q + 2.0 * p * Math.cos(phi);
    double smallest = q + 2.0 * p * Math.cos(phi + 2.0 * Math.PI / 3.0);
    double middle = 3.0 * q - largest - smallest;
    double[] sorted = {smallest, middle, largest};
    Arrays.sort(sorted);
    return sorted;
  }
}
