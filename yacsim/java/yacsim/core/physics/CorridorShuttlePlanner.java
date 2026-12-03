// Copyright (c) 2026 Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Translation2d;

/**
 * Helper for targeting parabolic game-piece shuttles into clean alliance-side corridor openings
 * (such as North/South Trenches) rather than scattering pieces into central Towers or obstacles.
 */
public final class CorridorShuttlePlanner {
  public record CorridorLandingZone(double minX, double maxX, double minY, double maxY) {
    public CorridorLandingZone {
      if (maxX < minX || maxY < minY) {
        throw new IllegalArgumentException("Corridor bounds must have max >= min");
      }
    }

    public Translation2d center() {
      return new Translation2d(0.5 * (minX + maxX), 0.5 * (minY + maxY));
    }

    public Translation2d sample(double fracX, double fracY) {
      double fx = Math.max(0.0, Math.min(1.0, fracX));
      double fy = Math.max(0.0, Math.min(1.0, fracY));
      return new Translation2d(minX + fx * (maxX - minX), minY + fy * (maxY - minY));
    }
  }

  private CorridorShuttlePlanner() {}

  /**
   * Selects the closest corridor in {@code corridors} to {@code launchPos} and launches a conserved
   * 3D parabolic arc into that corridor on {@code arenaSim}.
   */
  public static Translation2d launchToNearestCorridor(
      GamePieceArenaPhysicsSim arenaSim,
      Translation2d launchPos,
      double launchZ,
      List<CorridorLandingZone> corridors,
      double fracX,
      double fracY) {
    Objects.requireNonNull(arenaSim, "arenaSim must not be null");
    Objects.requireNonNull(launchPos, "launchPos must not be null");
    if (corridors == null || corridors.isEmpty()) {
      throw new IllegalArgumentException("corridors must not be empty");
    }
    CorridorLandingZone best = corridors.get(0);
    double bestDist = launchPos.getDistance(best.center());
    for (int i = 1; i < corridors.size(); i++) {
      CorridorLandingZone c = corridors.get(i);
      double d = launchPos.getDistance(c.center());
      if (d < bestDist) {
        bestDist = d;
        best = c;
      }
    }
    Translation2d landing = best.sample(fracX, fracY);
    arenaSim.launchParabolicArc(launchPos, launchZ, landing);
    return landing;
  }
}
