// Copyright (c) 2026 Nathan Moe / Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.ballistics;

import java.util.List;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.math.geometry.Translation3d;

/**
 * Orbit 1690 / HighTide 4414-inspired error-robustness shot selector.
 *
 * <p>Evaluates candidate {@code (launchSpeedMps, hoodPitchRad, backspinRadPerSec)} shots via RK4
 * and ranks them by a combined cost of landing range error plus partial-derivative sensitivity to
 * exit-speed and hood-angle disturbances.
 */
public final class RobustShotSelector {
  public record ShotCandidate(
      double launchSpeedMps, double hoodPitchRad, double backspinRadPerSec) {}

  public record EvaluatedShot(
      ShotCandidate candidate,
      double predictedRangeMeters,
      double entryAngleRad,
      double speedSensitivityMetersPerMps,
      double pitchSensitivityMetersPerRad,
      double robustnessCost) {}

  private static final double DV_MPS = 0.15;
  private static final double DPITCH_RAD = Math.toRadians(0.5);

  private RobustShotSelector() {}

  /** Selects the candidate minimizing range error + perturbation sensitivity. */
  public static Optional<EvaluatedShot> selectMostRobust(
      ProjectileSpec spec,
      AerodynamicCorrectionConfig aero,
      double launchHeightMeters,
      double targetHeightMeters,
      double targetRangeMeters,
      double sigmaSpeedMps,
      double sigmaPitchRad,
      List<ShotCandidate> candidates) {
    Objects.requireNonNull(spec, "spec");
    Objects.requireNonNull(aero, "aero");
    Objects.requireNonNull(candidates, "candidates");
    ProjectilePhysicsSim sim = new ProjectilePhysicsSim().withAerodynamicCorrections(aero);
    Translation3d launchPos = new Translation3d(0.0, 0.0, launchHeightMeters);

    EvaluatedShot best = null;
    for (ShotCandidate c : candidates) {
      Optional<ProjectilePhysicsSim.LandingObservation> nom =
          simulate(sim, spec, launchPos, targetHeightMeters, c.launchSpeedMps(), c.hoodPitchRad(),
              c.backspinRadPerSec());
      if (nom.isEmpty()) {
        continue;
      }
      double vHi = c.launchSpeedMps() + DV_MPS;
      double vLo = Math.max(1.0, c.launchSpeedMps() - DV_MPS);
      double pHi = Math.min(Math.PI * 0.49, c.hoodPitchRad() + DPITCH_RAD);
      double pLo = Math.max(0.05, c.hoodPitchRad() - DPITCH_RAD);
      if (vHi <= vLo + 1e-9 || pHi <= pLo + 1e-9) {
        continue;
      }
      Optional<ProjectilePhysicsSim.LandingObservation> vPlus =
          simulate(sim, spec, launchPos, targetHeightMeters, vHi,
              c.hoodPitchRad(), c.backspinRadPerSec());
      Optional<ProjectilePhysicsSim.LandingObservation> vMinus =
          simulate(sim, spec, launchPos, targetHeightMeters, vLo,
              c.hoodPitchRad(), c.backspinRadPerSec());
      Optional<ProjectilePhysicsSim.LandingObservation> pPlus =
          simulate(sim, spec, launchPos, targetHeightMeters, c.launchSpeedMps(),
              pHi, c.backspinRadPerSec());
      Optional<ProjectilePhysicsSim.LandingObservation> pMinus =
          simulate(sim, spec, launchPos, targetHeightMeters, c.launchSpeedMps(),
              pLo, c.backspinRadPerSec());
      if (vPlus.isEmpty() || vMinus.isEmpty() || pPlus.isEmpty() || pMinus.isEmpty()) {
        continue;
      }

      double dRdV =
          Math.abs(vPlus.get().horizontalRangeMeters() - vMinus.get().horizontalRangeMeters())
              / (vHi - vLo);
      double dRdP =
          Math.abs(pPlus.get().horizontalRangeMeters() - pMinus.get().horizontalRangeMeters())
              / (pHi - pLo);
      double rangeErr = Math.abs(nom.get().horizontalRangeMeters() - targetRangeMeters);
      double sensitivity = Math.hypot(dRdV * Math.abs(sigmaSpeedMps), dRdP * Math.abs(sigmaPitchRad));
      // Penalize shallow entry angles (< 35 deg)
      double shallowPenalty = Math.max(0.0, Math.toRadians(35.0) - nom.get().entryAngleRad());
      double cost = rangeErr + sensitivity + 0.25 * shallowPenalty;

      if (best == null || cost < best.robustnessCost()) {
        best =
            new EvaluatedShot(
                c, nom.get().horizontalRangeMeters(), nom.get().entryAngleRad(), dRdV, dRdP, cost);
      }
    }
    return Optional.ofNullable(best);
  }

  private static Optional<ProjectilePhysicsSim.LandingObservation> simulate(
      ProjectilePhysicsSim sim,
      ProjectileSpec spec,
      Translation3d launchPos,
      double targetZ,
      double speed,
      double pitch,
      double backspin) {
    Translation3d vel = new Translation3d(speed * Math.cos(pitch), 0.0, speed * Math.sin(pitch));
    Translation3d spin = new Translation3d(0.0, -backspin, 0.0);
    return sim.simulateToLanding(spec, launchPos, vel, spin, targetZ, 0.002, 4.0);
  }
}
