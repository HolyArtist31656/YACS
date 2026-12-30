// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.ballistics;

import java.util.Objects;

/**
 * Physical specification of an FRC airborne game piece for RK4 3D ballistic simulation with
 * gravity, quadratic aerodynamic drag, and Magnus spin lift.
 *
 * @param name Display name of the game piece (for example {@code "Fuel"} or {@code "Note"}).
 * @param massKg Mass in kilograms (must be positive).
 * @param radiusMeters Effective collision/aerodynamic radius in meters (must be positive).
 * @param dragCoefficient Dimensionless drag coefficient ({@code Cd >= 0}, ~0.47 for a smooth
 *     sphere).
 * @param airDensityKgPerM3 Ambient air density in kg/m^3 (sea-level standard {@code 1.225}).
 * @param magnusLiftCoefficient Dimensionless Magnus spin-lift scaling factor ({@code >= 0}).
 * @param gravityMps2 Downward gravitational acceleration magnitude in m/s^2 (standard {@code
 *     9.80665}).
 * @param restitution Floor bounce restitution in {@code [0.0, 1.0]} ({@code 0.0} stops on floor).
 */
public record ProjectileSpec(
    String name,
    double massKg,
    double radiusMeters,
    double dragCoefficient,
    double airDensityKgPerM3,
    double magnusLiftCoefficient,
    double gravityMps2,
    double restitution) {

  /** Standard sea-level air density (kg/m^3). */
  public static final double STANDARD_AIR_DENSITY_KG_PER_M3 = 1.225;

  /** Standard Earth gravity (m/s^2). */
  public static final double STANDARD_GRAVITY_MPS2 = 9.80665;

  /** Compact constructor validating positive mass/radius and non-negative coefficients. */
  public ProjectileSpec {
    Objects.requireNonNull(name, "name");
    if (name.isBlank()) {
      throw new IllegalArgumentException("Projectile name must not be blank.");
    }
    if (massKg <= 0.0 || !Double.isFinite(massKg)) {
      throw new IllegalArgumentException("massKg must be positive and finite.");
    }
    if (radiusMeters <= 0.0 || !Double.isFinite(radiusMeters)) {
      throw new IllegalArgumentException("radiusMeters must be positive and finite.");
    }
    if (dragCoefficient < 0.0 || !Double.isFinite(dragCoefficient)) {
      throw new IllegalArgumentException("dragCoefficient must be non-negative and finite.");
    }
    if (airDensityKgPerM3 < 0.0 || !Double.isFinite(airDensityKgPerM3)) {
      throw new IllegalArgumentException("airDensityKgPerM3 must be non-negative and finite.");
    }
    if (magnusLiftCoefficient < 0.0 || !Double.isFinite(magnusLiftCoefficient)) {
      throw new IllegalArgumentException("magnusLiftCoefficient must be non-negative and finite.");
    }
    if (gravityMps2 < 0.0 || !Double.isFinite(gravityMps2)) {
      throw new IllegalArgumentException("gravityMps2 must be non-negative and finite.");
    }
    if (restitution < 0.0 || restitution > 1.0 || !Double.isFinite(restitution)) {
      throw new IllegalArgumentException("restitution must be in [0.0, 1.0].");
    }
  }

  /** @return Cross-sectional area ({@code pi * r^2}) in square meters. */
  public double crossSectionAreaM2() {
    return Math.PI * radiusMeters * radiusMeters;
  }

  /**
   * Preset for a 2026 REBUILT-style 5.91-inch (0.15 m diameter) foam spherical Fuel projectile.
   *
   * @return {@link ProjectileSpec} for spherical foam Fuel.
   */
  public static ProjectileSpec frcFuel2026() {
    return new ProjectileSpec(
        "Fuel",
        0.22,
        0.075,
        0.47,
        STANDARD_AIR_DENSITY_KG_PER_M3,
        0.15,
        STANDARD_GRAVITY_MPS2,
        0.35);
  }

  /**
   * Fuel preset that reproduces the arena ball of YAPS (MuJoCo 4.1.0) instead of the YACS default.
   *
   * <p>Use it with {@link AerodynamicCorrectionConfig#yapsMujocoParity()}. The numbers follow from
   * the YAPS ball: mass 0.2155 kg, MuJoCo {@code fluidcoef="0.2350 0.2350 0.065625 0 0.80"} and the
   * carpet contact {@code solref="0.036 0.138"}, {@code solimp="0.9 0.95 0.001"}, {@code condim=6},
   * sliding friction 1.1.
   *
   * <ul>
   *   <li>Drag: {@code Cd = 2 * blunt = 0.47}.
   *   <li>Magnus: {@code Cm = (8 / 3) * (magnus - 1 / 2) = 0.80}. MuJoCo's added-mass coupling
   *       cancels half a unit of its Magnus coefficient for a sphere.
   *   <li>Restitution: {@code exp(-2 * z * acos(z) / sqrt(1 - z * z)) = 0.667977} with the
   *       effective damping ratio {@code z = 0.139633} of that contact.
   * </ul>
   *
   * <p>Over 50 shot states (6.7 to 11.9 m/s, up to 88 rad/s of spin) this pair lands within 2 mm
   * of the MuJoCo force law at a 1.85 m target plane, and within 14 mm of YAPS at its 2 ms step.
   * {@link #frcFuel2026()} is off by 0.29 m RMS on the same shots.
   *
   * @return {@link ProjectileSpec} matching the YAPS arena Fuel.
   */
  public static ProjectileSpec frcFuel2026YapsParity() {
    return new ProjectileSpec(
        "Fuel",
        0.2155,
        0.075,
        0.47,
        STANDARD_AIR_DENSITY_KG_PER_M3,
        0.8,
        STANDARD_GRAVITY_MPS2,
        0.667977);
  }

  /**
   * Preset for a 2024 CRESCENDO foam torus Note.
   *
   * @return {@link ProjectileSpec} for a Note.
   */
  public static ProjectileSpec frcNote2024() {
    return new ProjectileSpec(
        "Note",
        0.235,
        0.178,
        0.55,
        STANDARD_AIR_DENSITY_KG_PER_M3,
        0.05,
        STANDARD_GRAVITY_MPS2,
        0.15);
  }

  /**
   * Preset for a 2025 REEFSCAPE PVC Coral tube.
   *
   * @return {@link ProjectileSpec} for Coral.
   */
  public static ProjectileSpec frcCoral2025() {
    return new ProjectileSpec(
        "Coral",
        0.65,
        0.057,
        0.82,
        STANDARD_AIR_DENSITY_KG_PER_M3,
        0.0,
        STANDARD_GRAVITY_MPS2,
        0.20);
  }

  /**
   * Vacuum ballistic preset (zero drag and zero Magnus lift) for analytical comparison tests.
   *
   * @param name Display name.
   * @param massKg Mass in kilograms.
   * @param radiusMeters Radius in meters.
   * @return Zero-drag {@link ProjectileSpec}.
   */
  public static ProjectileSpec vacuum(String name, double massKg, double radiusMeters) {
    return new ProjectileSpec(
        name, massKg, radiusMeters, 0.0, 0.0, 0.0, STANDARD_GRAVITY_MPS2, 0.0);
  }
}
