// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static yacsim.core.physics.FieldOrigin.BLUE;
import static yacsim.core.physics.FieldOrigin.CENTER_RED;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.ballistics.FieldObstacle3d;
import yacsim.core.ballistics.ProjectilePhysicsSim;
import yacsim.core.ballistics.ProjectileSpec;
import yacsim.core.physics.GamePieceArenaPhysicsSim.ObstacleRect;
import yacsim.core.physics.GamePieceArenaPhysicsSim.RobotBodyState;

/** The same match has to play out the same way, whichever origin the robot code uses. */
class FieldOriginTest {
  private static final double L = ArenaGamePiecePhysicsConfig.DEFAULT_FIELD_LENGTH_METERS;
  private static final double W = ArenaGamePiecePhysicsConfig.DEFAULT_FIELD_WIDTH_METERS;
  private static final double EPS = 1e-9;

  @Test
  void centerRedIsTheDefaultOfEveryConfig() {
    assertEquals(CENTER_RED, ArenaGamePiecePhysicsConfig.defaults().fieldOrigin());
    assertEquals(CENTER_RED, RobotBoundaryConfig.defaults().fieldOrigin());
    assertEquals(CENTER_RED, new RobotBoundaryConfig(0.8, 0.8, 0.01, 0.9, L, W).fieldOrigin());
    assertEquals(
        CENTER_RED,
        new ArenaGamePiecePhysicsConfig(0.075, 9.81, 0.5, 0.6, 0.5, 0.9, 0.1, 2.0, 2, L, W)
            .fieldOrigin());
  }

  @Test
  void toBuilderKeepsTheOrigin() {
    assertEquals(
        BLUE,
        ArenaGamePiecePhysicsConfig.builder().fieldOrigin(BLUE).build().toBuilder()
            .build()
            .fieldOrigin());
    assertEquals(BLUE, boundary(BLUE).toBuilder().build().fieldOrigin());
  }

  @Test
  void blueCornerPointsMoveToTheCenterWithXTowardTheBlueWall() {
    Pose2d pose =
        BLUE.convert(new Pose2d(2.0, 1.0, Rotation2d.fromDegrees(30.0)), CENTER_RED, 16.0, 8.0);
    assertEquals(6.0, pose.getX(), EPS);
    assertEquals(3.0, pose.getY(), EPS);
    assertEquals(-150.0, pose.getRotation().getDegrees(), EPS);

    Translation3d speed = BLUE.convertDirection(new Translation3d(1.0, -2.0, 3.0), CENTER_RED);
    assertEquals(new Translation3d(-1.0, 2.0, 3.0), speed);

    BoundingBox3d box =
        BLUE.convert(new BoundingBox3d(4.0, 3.0, 0.1, 5.0, 3.5, 1.2), CENTER_RED, 16.0, 8.0);
    assertEquals(new BoundingBox3d(3.0, 0.5, 0.1, 4.0, 1.0, 1.2), box);
  }

  @Test
  void convertingThereAndBackChangesNothing() {
    Pose3d pose = new Pose3d(3.1, 6.2, 0.4, new Rotation3d(0.2, -0.3, 1.1));
    Pose3d back = CENTER_RED.convert(BLUE.convert(pose, CENTER_RED, L, W), BLUE, L, W);
    assertPose(pose, back, EPS);
    assertSame(pose, BLUE.convert(pose, BLUE, L, W));
  }

  @ParameterizedTest
  @EnumSource(FieldOrigin.class)
  void gamePiecesBounceOffAllFourWalls(FieldOrigin origin) {
    double radius = ArenaGamePiecePhysicsConfig.DEFAULT_RADIUS_METERS;
    double middleX = 0.5 * (origin.minWall(L) + origin.maxWall(L));
    double middleY = 0.5 * (origin.minWall(W) + origin.maxWall(W));
    double[][] directions = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (double[] d : directions) {
      GamePieceArenaPhysicsSim arena = arena(origin);
      arena.spawnPiece(middleX, middleY, radius, 12.0 * d[0], 12.0 * d[1], 0.0);
      double farthest = 0.0;
      for (int tick = 0; tick < 100; tick++) {
        arena.step(0.02, List.of());
        Pose3d p = arena.getPiecePoses()[0];
        farthest = Math.max(farthest, (p.getX() - middleX) * d[0] + (p.getY() - middleY) * d[1]);
      }
      double contact = (d[0] != 0.0 ? 0.5 * L : 0.5 * W) - radius;
      // The bounce can fall between two ticks, and a piece moves at most 0.24 m per tick.
      assertTrue(farthest <= contact + EPS && farthest > contact - 0.24, "stopped at " + farthest);
      assertTrue(arena.getBounceCount() >= 1);
    }
  }

  @Test
  void aBusyArenaPlaysOutTheSameInBothOrigins() {
    GamePieceArenaPhysicsSim blue = arena(BLUE);
    GamePieceArenaPhysicsSim center = arena(CENTER_RED);
    blue.addStaticObstacle(new ObstacleRect(4.0, 3.4, 5.2, 4.6));
    center.addStaticObstacle(
        new ObstacleRect(0.5 * L - 5.2, 0.5 * W - 4.6, 0.5 * L - 4.0, 0.5 * W - 3.4));

    Random random = new Random(2181);
    for (int i = 0; i < 25; i++) {
      Translation3d p =
          new Translation3d(
              6.0 + 4.0 * random.nextDouble(),
              0.5 + 7.0 * random.nextDouble(),
              random.nextDouble());
      Translation3d v =
          new Translation3d(
              8.0 * random.nextDouble() - 4.0,
              8.0 * random.nextDouble() - 4.0,
              random.nextDouble());
      spawn(blue, p, v);
      spawn(center, toCenter(p), BLUE.convertDirection(v, CENTER_RED));
    }
    Translation2d from = new Translation2d(6.5, 4.0);
    Translation2d to = new Translation2d(2.5, 4.2);
    blue.launchParabolicArc(from, 0.56, to);
    center.launchParabolicArc(toCenter(from), 0.56, toCenter(to));
    Translation3d exit = new Translation3d(5.4, 4.0, 0.85);
    Translation3d exitSpeed = new Translation3d(2.0, 0.3, -0.3);
    blue.enqueueChuteReturn(0.0, exit, exitSpeed);
    center.enqueueChuteReturn(0.0, toCenter(exit), BLUE.convertDirection(exitSpeed, CENTER_RED));

    int takenInBlue = 0;
    int takenInCenter = 0;
    // 150 ticks: collisions amplify rounding errors, so a longer match drifts apart by itself.
    for (int tick = 1; tick <= 150; tick++) {
      double now = tick * 0.02;
      Pose2d robot = new Pose2d(5.8 + now, 4.0, Rotation2d.fromDegrees(20.0));
      Pose2d robotInCenter = BLUE.convert(robot, CENTER_RED, L, W);
      blue.releaseReadyChuteReturns(now);
      center.releaseReadyChuteReturns(now);
      if (tick % 25 == 0) {
        IntakeFootprintConfig intake = IntakeFootprintConfig.defaults();
        takenInBlue += blue.consumeInIntakeFootprint(robot, intake, 2);
        takenInCenter += center.consumeInIntakeFootprint(robotInCenter, intake, 2);
      }
      blue.step(0.02, List.of(body(robot, 1.0)));
      center.step(0.02, List.of(body(robotInCenter, -1.0)));

      Pose3d[] expected = blue.getPiecePoses();
      Pose3d[] actual = center.getPiecePoses();
      assertEquals(expected.length, actual.length, "tick " + tick);
      for (int i = 0; i < expected.length; i++) {
        Translation3d e = toCenter(expected[i].getTranslation());
        assertEquals(0.0, e.getDistance(actual[i].getTranslation()), 1e-6, "tick " + tick);
      }
    }
    assertEquals(takenInBlue, takenInCenter);
    assertEquals(blue.getBounceCount(), center.getBounceCount());
    assertEquals(blue.getBallCollisionCount(), center.getBallCollisionCount());
    assertEquals(blue.getRobotBumpCount(), center.getRobotBumpCount());
    assertTrue(blue.getBounceCount() > 0 && blue.getBallCollisionCount() > 0);
    assertTrue(blue.getRobotBumpCount() > 0 && blue.getChuteReturnsReleased() > 0);
  }

  @Test
  void robotsAreClampedToTheSameWallsInBothOrigins() {
    Random random = new Random(1);
    for (int i = 0; i < 500; i++) {
      Translation2d p =
          new Translation2d(24.0 * random.nextDouble() - 4.0, 16.0 * random.nextDouble() - 4.0);
      double heading = 2.0 * Math.PI * random.nextDouble();
      Translation2d blue = boundary(BLUE).clampInsideWalls(p, heading, 0.3);
      Translation2d center =
          boundary(CENTER_RED).clampInsideWalls(toCenter(p), heading + Math.PI, 0.3);
      assertEquals(0.0, toCenter(blue).getDistance(center), EPS);
    }
  }

  @Test
  void aRobotAtTheCenterOfTheFieldIsNotMoved() {
    Translation2d center =
        RobotBoundaryConfig.defaults().clampInsideWalls(new Translation2d(), 0.4, 0.3);
    assertEquals(0.0, center.getNorm(), EPS);
  }

  @Test
  void robotSpacingEndsTheSameInBothOrigins() {
    double[] xs = {0.2, 0.5, 0.7, 16.3, 8.0, 8.3};
    double[] ys = {0.1, 0.3, 7.9, 8.1, 4.0, 4.1};
    double[] centerXs = new double[xs.length];
    double[] centerYs = new double[ys.length];
    for (int i = 0; i < xs.length; i++) {
      centerXs[i] = 0.5 * L - xs[i];
      centerYs[i] = 0.5 * W - ys[i];
    }
    boundary(BLUE).resolveMultiRobotSpacing(xs, ys, 6);
    boundary(CENTER_RED).resolveMultiRobotSpacing(centerXs, centerYs, 6);
    for (int i = 0; i < xs.length; i++) {
      assertEquals(0.5 * L - xs[i], centerXs[i], EPS);
      assertEquals(0.5 * W - ys[i], centerYs[i], EPS);
    }
  }

  @Test
  void aShotScoresInBothOriginsAndAnObstacleTurnedOnTheFieldStillBlocksIt() {
    FieldObstacle3d goal =
        FieldObstacle3d.axisAlignedTarget("hub", new BoundingBox3d(5.2, 2.4, 1.6, 6.4, 3.6, 1.83));
    FieldObstacle3d plate =
        new FieldObstacle3d(
            "plate",
            new BoundingBox3d(-0.05, -1.0, -0.5, 0.05, 1.0, 0.5),
            new Pose3d(3.0, 3.0, 2.2, new Rotation3d(0.0, 0.2, 0.6)),
            false);
    for (List<FieldObstacle3d> field : List.of(List.of(goal), List.of(plate, goal))) {
      ProjectilePhysicsSim blue = new ProjectilePhysicsSim().addObstacles(field);
      ProjectilePhysicsSim center =
          new ProjectilePhysicsSim()
              .addObstacles(
                  field.stream().map(o -> o.convertOrigin(BLUE, CENTER_RED, L, W)).toList());
      Translation3d start = new Translation3d(1.7, 3.0, 0.65);
      double hood = Math.toRadians(62.0);
      Translation3d speed = new Translation3d(8.0 * Math.cos(hood), 0.1, 8.0 * Math.sin(hood));
      Translation3d spin = new Translation3d(0.0, -50.0, 5.0);
      blue.launch(ProjectileSpec.frcFuel2026(), start, speed, spin);
      center.launch(
          ProjectileSpec.frcFuel2026(),
          toCenter(start),
          BLUE.convertDirection(speed, CENTER_RED),
          BLUE.convertDirection(spin, CENTER_RED));
      for (int tick = 0; tick < 100; tick++) {
        blue.step(0.02);
        center.step(0.02);
        Translation3d expected = toCenter(blue.getProjectiles().getFirst().positionMeters());
        Translation3d actual = center.getProjectiles().getFirst().positionMeters();
        assertEquals(0.0, expected.getDistance(actual), 1e-6, "tick " + tick);
      }
      assertEquals(field.size() == 1 ? 1 : 0, blue.getScoredCount());
      assertEquals(blue.getScoredCount(), center.getScoredCount());
      assertEquals(
          blue.getProjectiles().getFirst().hitObstacleName(),
          center.getProjectiles().getFirst().hitObstacleName());
    }
  }

  @Test
  void theFieldFileSaysWhichOriginAndSizeItUses(@TempDir Path dir) throws IOException {
    Path blue =
        write(dir, "\"fieldOrigin\":\"BLUE\",\"fieldLengthMeters\":16,\"fieldWidthMeters\":8,");
    BoundingBox3d box = FieldObstacle3d.loadFieldManifest(blue).getFirst().localBounds();
    assertEquals(new BoundingBox3d(3.0, 0.5, 0.0, 4.0, 1.0, 1.2), box);

    Path center = write(dir, "\"fieldOrigin\":\"CENTER_RED\",");
    BoundingBox3d unchanged = new BoundingBox3d(4.0, 3.0, 0.0, 5.0, 3.5, 1.2);
    assertEquals(unchanged, FieldObstacle3d.loadFieldManifest(center).getFirst().localBounds());
    assertEquals(
        BLUE.convert(unchanged, CENTER_RED, L, W),
        FieldObstacle3d.loadFieldManifest(center, BLUE).getFirst().localBounds());
  }

  @ParameterizedTest
  @ValueSource(
      strings = {
        "\"fieldOrigin\":\"CENTER\",",
        "\"fieldOrigin\":1,",
        "\"fieldLengthMeters\":0,",
        "\"fieldWidthMeters\":\"8\","
      })
  void aWrongOriginOrSizeInTheFieldFileIsRefused(String header, @TempDir Path dir)
      throws IOException {
    Path file = write(dir, header);
    assertThrows(IllegalArgumentException.class, () -> FieldObstacle3d.loadFieldManifest(file));
  }

  private static Path write(Path dir, String header) throws IOException {
    return Files.writeString(
        dir.resolve("yacsim-field.json"),
        "{"
            + header
            + "\"obstacles\":[{\"name\":\"box\",\"minMeters\":[4,3,0],\"maxMeters\":[5,3.5,1.2]}]}");
  }

  private static GamePieceArenaPhysicsSim arena(FieldOrigin origin) {
    return new GamePieceArenaPhysicsSim(
        ArenaGamePiecePhysicsConfig.builder().fieldOrigin(origin).build());
  }

  private static RobotBoundaryConfig boundary(FieldOrigin origin) {
    return RobotBoundaryConfig.builder().fieldOrigin(origin).build();
  }

  private static void spawn(GamePieceArenaPhysicsSim arena, Translation3d p, Translation3d v) {
    arena.spawnPiece(p.getX(), p.getY(), p.getZ(), v.getX(), v.getY(), v.getZ());
  }

  private static RobotBodyState body(Pose2d pose, double vx) {
    double heading = pose.getRotation().getRadians();
    return new RobotBodyState(pose.getX(), pose.getY(), heading, vx, 0.0, 0.44, false);
  }

  private static Translation2d toCenter(Translation2d p) {
    return BLUE.convert(p, CENTER_RED, L, W);
  }

  private static Translation3d toCenter(Translation3d p) {
    return BLUE.convert(p, CENTER_RED, L, W);
  }

  private static void assertPose(Pose3d expected, Pose3d actual, double tolerance) {
    assertEquals(
        0.0, expected.getTranslation().getDistance(actual.getTranslation()), tolerance, "position");
    // The angle of a rotation that changes nothing can be 0 or a full turn.
    double angle = actual.getRotation().relativeTo(expected.getRotation()).getAngle();
    assertEquals(0.0, Math.IEEEremainder(angle, 2.0 * Math.PI), 1e-6, "rotation");
  }
}
