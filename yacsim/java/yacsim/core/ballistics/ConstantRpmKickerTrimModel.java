// Copyright (c) 2026 Nathan Moe / Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.ballistics;

/**
 * FRC 2056-inspired constant-RPM flywheel + variable kicker-spin / hood release-angle model with a
 * single scalar per-event exit-velocity trim coefficient for worn or varied game pieces.
 */
public final class ConstantRpmKickerTrimModel {
  public static final double MIN_TRIM_SCALE = 0.80;
  public static final double MAX_TRIM_SCALE = 1.20;

  public record LaunchOutput(
      double effectiveExitSpeedMps, double hoodPitchRad, double backspinRadPerSec) {}

  private final double nominalFlywheelSpeedMps;
  private final double minHoodPitchRad;
  private final double maxHoodPitchRad;
  private double eventExitVelocityTrim = 1.0;

  public ConstantRpmKickerTrimModel(
      double nominalFlywheelSpeedMps, double minHoodPitchRad, double maxHoodPitchRad) {
    if (!Double.isFinite(nominalFlywheelSpeedMps) || nominalFlywheelSpeedMps <= 0.0) {
      throw new IllegalArgumentException("nominalFlywheelSpeedMps must be positive");
    }
    if (!Double.isFinite(minHoodPitchRad)
        || !Double.isFinite(maxHoodPitchRad)
        || minHoodPitchRad <= 0.0
        || maxHoodPitchRad <= minHoodPitchRad
        || maxHoodPitchRad >= Math.PI * 0.5) {
      throw new IllegalArgumentException("Invalid hood pitch bounds");
    }
    this.nominalFlywheelSpeedMps = nominalFlywheelSpeedMps;
    this.minHoodPitchRad = minHoodPitchRad;
    this.maxHoodPitchRad = maxHoodPitchRad;
  }

  public void setEventExitVelocityTrim(double scale) {
    if (!Double.isFinite(scale)) {
      throw new IllegalArgumentException("scale must be finite");
    }
    this.eventExitVelocityTrim = Math.clamp(scale, MIN_TRIM_SCALE, MAX_TRIM_SCALE);
  }

  public double getEventExitVelocityTrim() {
    return eventExitVelocityTrim;
  }

  /** Computes clamped hood pitch and trimmed exit speed for desired horizontal speed. */
  public LaunchOutput compute(double desiredHorizontalSpeedMps, double desiredBackspinRadPerSec) {
    double exitSpeed = nominalFlywheelSpeedMps * eventExitVelocityTrim;
    double cosPitch =
        Double.isFinite(desiredHorizontalSpeedMps)
            ? Math.clamp(desiredHorizontalSpeedMps / exitSpeed, 0.0, 1.0)
            : 0.5;
    double pitch = Math.clamp(Math.acos(cosPitch), minHoodPitchRad, maxHoodPitchRad);
    double spin = Double.isFinite(desiredBackspinRadPerSec) ? desiredBackspinRadPerSec : 0.0;
    return new LaunchOutput(exitSpeed, pitch, spin);
  }
}
