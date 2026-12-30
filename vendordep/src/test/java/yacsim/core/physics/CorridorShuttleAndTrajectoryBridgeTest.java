// Copyright (c) 2026 Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;
import yacsim.core.advantagescope.AdvantageScopeTrajectoryBridge;

class CorridorShuttleAndTrajectoryBridgeTest {

  @Test
  void shuttleSelectsNearestNorthOrSouthTrenchCorridorAndSpawnsArc() {
    GamePieceArenaPhysicsSim arena =
        new GamePieceArenaPhysicsSim(
            ArenaGamePiecePhysicsConfig.builder().fieldOrigin(FieldOrigin.BLUE).build());
    var southTrench = new CorridorShuttlePlanner.CorridorLandingZone(2.35, 3.55, 0.70, 1.35);
    var northTrench = new CorridorShuttlePlanner.CorridorLandingZone(2.35, 3.55, 6.85, 7.50);
    List<CorridorShuttlePlanner.CorridorLandingZone> corridors = List.of(southTrench, northTrench);

    Translation2d northLanding =
        CorridorShuttlePlanner.launchToNearestCorridor(
            arena, new Translation2d(7.5, 6.2), 0.56, corridors, 0.5, 0.5);
    Translation2d southLanding =
        CorridorShuttlePlanner.launchToNearestCorridor(
            arena, new Translation2d(7.5, 1.8), 0.56, corridors, 0.5, 0.5);

    assertTrue(northLanding.getY() >= 6.85 && northLanding.getY() <= 7.50);
    assertTrue(southLanding.getY() >= 0.70 && southLanding.getY() <= 1.35);
    assertEquals(2, arena.getActivePieceCount());
  }

  @Test
  void trajectoryBridgeConvertsWaypointsToElevatedPose3dArray() {
    Pose3d[] poses =
        AdvantageScopeTrajectoryBridge.toTrajectoryPoses(
            List.of(new Translation2d(1.0, 2.0), new Translation2d(3.5, 4.5)), 0.05);
    assertEquals(2, poses.length);
    assertEquals(1.0, poses[0].getX(), 1e-6);
    assertEquals(0.05, poses[0].getZ(), 1e-6);
    assertEquals(4.5, poses[1].getY(), 1e-6);
  }
}
