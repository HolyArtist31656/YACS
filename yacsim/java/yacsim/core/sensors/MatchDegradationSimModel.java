// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.sensors;

/**
 * Deterministic mid-match mechanism and battery degradation simulator for testing online
 * forgetting-factor RLS capability trackers and endgame stopping solvers.
 *
 * <p>Applies a smooth ramp or step multiplier to baseline cycle time after {@code
 * degradationStartSec} to model battery voltage sag, intake wear, or sustained defensive drag.
 */
public final class MatchDegradationSimModel {

  private final double baselineCycleSec;
  private final double degradationStartSec;
  private final double maxMultiplier;
  private final double rampDurationSec;

  /**
   * Creates a deterministic cycle-time degradation model.
   *
   * @param baselineCycleSec healthy robot cycle time in seconds (&gt; 0)
   * @param degradationStartSec match time when degradation begins (&gt;= 0)
   * @param maxMultiplier peak cycle-time multiplier (&gt;= 1.0, e.g. 1.5 for 50% slower cycles)
   * @param rampDurationSec seconds to ramp from 1.0 to {@code maxMultiplier} (&gt;= 0; 0 for step)
   */
  public MatchDegradationSimModel(
      double baselineCycleSec,
      double degradationStartSec,
      double maxMultiplier,
      double rampDurationSec) {
    if (!Double.isFinite(baselineCycleSec) || baselineCycleSec <= 0.0) {
      throw new IllegalArgumentException("baselineCycleSec must be finite and > 0");
    }
    if (!Double.isFinite(degradationStartSec) || degradationStartSec < 0.0) {
      throw new IllegalArgumentException("degradationStartSec must be finite and >= 0");
    }
    if (!Double.isFinite(maxMultiplier) || maxMultiplier < 1.0) {
      throw new IllegalArgumentException("maxMultiplier must be finite and >= 1.0");
    }
    if (!Double.isFinite(rampDurationSec) || rampDurationSec < 0.0) {
      throw new IllegalArgumentException("rampDurationSec must be finite and >= 0");
    }
    this.baselineCycleSec = baselineCycleSec;
    this.degradationStartSec = degradationStartSec;
    this.maxMultiplier = maxMultiplier;
    this.rampDurationSec = rampDurationSec;
  }

  /**
   * Computes simulated cycle time at {@code matchTimeSec}.
   *
   * @param matchTimeSec elapsed match time in seconds
   * @return degraded cycle time in seconds
   */
  public double simulatedCycleTimeSeconds(double matchTimeSec) {
    if (!Double.isFinite(matchTimeSec) || matchTimeSec <= degradationStartSec) {
      return baselineCycleSec;
    }
    if (rampDurationSec <= 0.0) {
      return baselineCycleSec * maxMultiplier;
    }
    double frac = Math.min(1.0, (matchTimeSec - degradationStartSec) / rampDurationSec);
    double mult = 1.0 + frac * (maxMultiplier - 1.0);
    return baselineCycleSec * mult;
  }
}
