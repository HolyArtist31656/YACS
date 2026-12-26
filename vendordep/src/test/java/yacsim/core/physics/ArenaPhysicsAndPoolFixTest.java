// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.advantagescope.AdvantageScopeComponentBridge;
import yacsim.core.ballistics.FieldObstacle3d;
import yacsim.core.ballistics.ProjectilePhysicsSim;
import yacsim.core.ballistics.ProjectileSpec;

class ArenaPhysicsAndPoolFixTest {

  @Test
  void projectilePhysicsSimRetainsCumulativeScoredCountBeyondMaxActivePoolCap() {
    FieldObstacle3d hub =
        new FieldObstacle3d(
            "BlueHub",
            new BoundingBox3d(-0.6, -0.6, -0.4, 0.6, 0.6, 0.4),
            new Pose3d(new Translation3d(4.0, 4.0, 2.0), new Rotation3d()),
            true);
    ProjectilePhysicsSim sim =
        new ProjectilePhysicsSim().withMaxActiveProjectiles(16).addObstacle(hub);
    ProjectileSpec spec = ProjectileSpec.frcFuel2026();

    // Launch 60 sequential shots that each hit the Hub (exceeding the 16-entry retention cap)
    for (int i = 0; i < 60; i++) {
      sim.launch(
          spec,
          new Translation3d(3.9, 4.0, 2.0),
          new Translation3d(4.0, 0.0, 0.0),
          new Translation3d());
      sim.step(0.05);
    }

    assertEquals(
        60,
        sim.getScoredCount(),
        "Cumulative scored count must not be lost when settled projectiles are evicted");
  }

  @Test
  void arenaGamePiecePhysicsConservesPiecesWithBouncesCollisionsShuttlesAndChuteReturns() {
    GamePieceArenaPhysicsSim arena =
        new GamePieceArenaPhysicsSim(
            ArenaGamePiecePhysicsConfig.builder().fieldOrigin(FieldOrigin.BLUE).build());
    arena.addStaticObstacle(new GamePieceArenaPhysicsSim.ObstacleRect(4.0, 3.4, 5.2, 4.6));
    arena.spawnFloorPiece(new Translation2d(7.0, 4.0));
    arena.spawnFloorPiece(new Translation2d(7.12, 4.0));
    arena.launchParabolicArc(new Translation2d(6.5, 4.0), 0.56, new Translation2d(2.5, 4.0));
    arena.enqueueChuteReturn(
        0.0, new Translation3d(5.4, 4.0, 0.85), new Translation3d(2.0, 0.0, -0.3));

    int initialTotal = arena.getActivePieceCount() + arena.getQueuedChuteCount();
    List<GamePieceArenaPhysicsSim.RobotBodyState> robots =
        List.of(new GamePieceArenaPhysicsSim.RobotBodyState(6.7, 4.0, 0.0, 2.0, 0.0, 0.44, false));

    for (int tick = 1; tick <= 150; tick++) {
      arena.releaseReadyChuteReturns(tick * 0.02);
      arena.step(0.02, robots);
    }

    assertEquals(
        initialTotal,
        arena.getActivePieceCount() + arena.getQueuedChuteCount(),
        "Total pieces across floor and chute queue must be conserved");
    assertEquals(1, arena.getChuteReturnsReleased());
    assertTrue(arena.getBounceCount() > 0, "Parabolic shuttle and chute return must bounce");
    assertTrue(arena.getBallCollisionCount() > 0, "Adjacent floor balls must collide and scatter");
    assertTrue(arena.getRobotBumpCount() > 0, "Moving robot bumper must kick floor balls");
  }

  @Test
  void directionalIntakeFootprintConsumesMultipleFrontBallsAndIgnoresRearBalls() {
    GamePieceArenaPhysicsSim arena =
        new GamePieceArenaPhysicsSim(
            ArenaGamePiecePhysicsConfig.builder().fieldOrigin(FieldOrigin.BLUE).build());
    // 2 balls inside front roller box, 1 ball behind robot
    arena.spawnFloorPiece(new Translation2d(2.50, 4.10));
    arena.spawnFloorPiece(new Translation2d(2.60, 3.85));
    arena.spawnFloorPiece(new Translation2d(1.40, 4.00));

    Pose2d robotPose = new Pose2d(2.0, 4.0, new Rotation2d());
    int grabbed = arena.consumeInIntakeFootprint(robotPose, IntakeFootprintConfig.defaults(), 3);
    assertEquals(2, grabbed, "Wide front roller should consume both front balls in one tick");
    assertEquals(1, arena.getActivePieceCount(), "Rear ball must remain untouched");
  }

  @Test
  void robotBoundaryConfigClampsRotatedBumperAndExtendedIntakeStrictlyInsideWalls() {
    RobotBoundaryConfig cfg = RobotBoundaryConfig.builder().fieldOrigin(FieldOrigin.BLUE).build();
    double ext = 0.30;
    for (int deg = 0; deg < 360; deg += 15) {
      double rad = Math.toRadians(deg);
      Translation2d clamped = cfg.clampInsideWalls(new Translation2d(0.0, 0.0), rad, ext);
      double cos = Math.cos(rad);
      double sin = Math.sin(rad);
      double[][] corners = {
        {0.5 * cfg.bumperLengthMeters() + ext, 0.5 * cfg.bumperWidthMeters()},
        {0.5 * cfg.bumperLengthMeters() + ext, -0.5 * cfg.bumperWidthMeters()},
        {-0.5 * cfg.bumperLengthMeters(), 0.5 * cfg.bumperWidthMeters()},
        {-0.5 * cfg.bumperLengthMeters(), -0.5 * cfg.bumperWidthMeters()}
      };
      for (double[] c : corners) {
        double wx = clamped.getX() + c[0] * cos - c[1] * sin;
        double wy = clamped.getY() + c[0] * sin + c[1] * cos;
        assertTrue(wx >= -1e-6 && wy >= -1e-6, "Rotated corner poked through wall at deg=" + deg);
      }
    }

    double[] xs = {5.0, 5.2, 5.4};
    double[] ys = {4.0, 4.0, 4.0};
    cfg.resolveMultiRobotSpacing(xs, ys, 6);
    for (int i = 0; i < xs.length; i++) {
      for (int j = i + 1; j < xs.length; j++) {
        double d = Math.hypot(xs[j] - xs[i], ys[j] - ys[i]);
        assertTrue(d >= cfg.minRobotSpacingMeters() - 0.02, "Robots overlapped: " + d);
      }
    }
  }

  @Test
  void advantageScopeComponentBridgeMatchesExactComponentCount() {
    Pose3d p0 = AdvantageScopeComponentBridge.restingPoseFromZeroed(0.175, 0.0, -0.525, 10.0);
    Pose3d[] exact = AdvantageScopeComponentBridge.buildComponentPoses(4, List.of(p0));
    assertEquals(4, exact.length);
    assertEquals(p0, exact[0]);
    assertEquals(new Pose3d(), exact[3]);
  }
}
