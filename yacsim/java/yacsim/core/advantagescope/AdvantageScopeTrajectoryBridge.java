// Copyright (c) 2026 Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.advantagescope;

import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/** Converts 2D planner waypoints into {@link Pose3d} arrays ready for AdvantageScope 3D Field. */
public final class AdvantageScopeTrajectoryBridge {
  private AdvantageScopeTrajectoryBridge() {}

  public static Pose3d[] toTrajectoryPoses(List<Translation2d> waypoints, double zHeightMeters) {
    if (waypoints == null || waypoints.isEmpty()) {
      return new Pose3d[0];
    }
    Pose3d[] poses = new Pose3d[waypoints.size()];
    for (int i = 0; i < waypoints.size(); i++) {
      Translation2d wp = waypoints.get(i);
      poses[i] = new Pose3d(new Translation3d(wp.getX(), wp.getY(), zHeightMeters), new Rotation3d());
    }
    return poses;
  }
}
