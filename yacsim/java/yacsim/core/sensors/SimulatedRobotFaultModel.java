// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.sensors;

import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Deterministic simulation fault injector modeling mid-match robot brownout/disconnect events with
 * realistic coast-down deceleration and optional recovery.
 *
 * <p>Enables end-to-end simulation testing of exogenous disabled-robot fault detection and
 * dynamic-to-static obstacle promotion.
 */
public final class SimulatedRobotFaultModel {

  private final double faultStartSec;
  private final double recoverySec;
  private final double coastDownDecelMps2;

  private Pose2d currentPose;
  private double vxMps;
  private double vyMps;
  private double omegaRadPerSec;
  private double lastTimestampSec = Double.NaN;
  private boolean faultActive = false;

  /**
   * Creates a deterministic robot disconnect/brownout fault model.
   *
   * @param initialPose starting field pose
   * @param faultStartSec match time when power/radio loss begins (&gt;= 0)
   * @param recoverySec match time when robot recovers ({@code Double.POSITIVE_INFINITY} for
   *     permanent disconnect)
   * @param coastDownDecelMps2 coast-down deceleration magnitude in m/s^2 (&gt; 0)
   */
  public SimulatedRobotFaultModel(
      Pose2d initialPose, double faultStartSec, double recoverySec, double coastDownDecelMps2) {
    this.currentPose = Objects.requireNonNull(initialPose, "initialPose must not be null");
    if (!Double.isFinite(faultStartSec) || faultStartSec < 0.0) {
      throw new IllegalArgumentException("faultStartSec must be finite and >= 0");
    }
    if (Double.isNaN(recoverySec) || recoverySec < faultStartSec) {
      throw new IllegalArgumentException("recoverySec must be >= faultStartSec");
    }
    if (!Double.isFinite(coastDownDecelMps2) || coastDownDecelMps2 <= 0.0) {
      throw new IllegalArgumentException("coastDownDecelMps2 must be finite and > 0");
    }
    this.faultStartSec = faultStartSec;
    this.recoverySec = recoverySec;
    this.coastDownDecelMps2 = coastDownDecelMps2;
  }

  /**
   * Steps the simulated robot forward to {@code timestampSec}. While the fault is active, commanded
   * velocities are ignored and the chassis coasts to a stop.
   *
   * @param timestampSec monotonic simulation timestamp in seconds
   * @param commandedVxMps desired field-relative X velocity in m/s
   * @param commandedVyMps desired field-relative Y velocity in m/s
   * @param commandedOmegaRadPerSec desired angular velocity in rad/s
   * @return updated ground-truth field pose
   */
  public Pose2d step(
      double timestampSec,
      double commandedVxMps,
      double commandedVyMps,
      double commandedOmegaRadPerSec) {
    if (!Double.isFinite(timestampSec)) {
      return currentPose;
    }
    double dt =
        Double.isNaN(lastTimestampSec) ? 0.0 : Math.max(0.0, timestampSec - lastTimestampSec);
    lastTimestampSec = timestampSec;
    faultActive = timestampSec >= faultStartSec && timestampSec < recoverySec;

    if (faultActive) {
      double speed = Math.hypot(vxMps, vyMps);
      if (speed > 1e-6 && dt > 0.0) {
        double nextSpeed = Math.max(0.0, speed - coastDownDecelMps2 * dt);
        double scale = nextSpeed / speed;
        vxMps *= scale;
        vyMps *= scale;
      } else {
        vxMps = 0.0;
        vyMps = 0.0;
      }
      double angDecel = coastDownDecelMps2 * 2.0 * dt;
      if (Math.abs(omegaRadPerSec) <= angDecel) {
        omegaRadPerSec = 0.0;
      } else {
        omegaRadPerSec -= Math.copySign(angDecel, omegaRadPerSec);
      }
    } else {
      vxMps = Double.isFinite(commandedVxMps) ? commandedVxMps : 0.0;
      vyMps = Double.isFinite(commandedVyMps) ? commandedVyMps : 0.0;
      omegaRadPerSec = Double.isFinite(commandedOmegaRadPerSec) ? commandedOmegaRadPerSec : 0.0;
    }

    if (dt > 0.0) {
      currentPose =
          new Pose2d(
              currentPose.getX() + vxMps * dt,
              currentPose.getY() + vyMps * dt,
              new Rotation2d(currentPose.getRotation().getRadians() + omegaRadPerSec * dt));
    }
    return currentPose;
  }

  /**
   * Returns true if the simulated fault is currently active.
   *
   * @return true during {@code [faultStartSec, recoverySec)}
   */
  public boolean isFaultActive() {
    return faultActive;
  }

  /**
   * Returns current simulated translational speed in m/s.
   *
   * @return linear speed in m/s
   */
  public double currentSpeedMps() {
    return Math.hypot(vxMps, vyMps);
  }

  /**
   * Returns the current ground-truth pose.
   *
   * @return simulated pose
   */
  public Pose2d currentPose() {
    return currentPose;
  }
}
