// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Deterministic 3D rigid-body arena game-piece physics engine simulating gravity, carpet bounce,
 * rolling friction, perimeter/obstacle bounces, elastic 3D ball-to-ball scattering, robot-bumper
 * bumping with front-intake exemption, directional wide-roller multi-piece intake, 3D parabolic
 * shuttling arcs, and timed chute return queues.
 *
 * <p>All positions and velocities use {@link ArenaGamePiecePhysicsConfig#fieldOrigin()}, also those
 * of robots and obstacles. The default is {@link FieldOrigin#CENTER_RED}.
 */
public final class GamePieceArenaPhysicsSim {

  /** Axis-aligned static field obstacle rectangle in meters. */
  public record ObstacleRect(double minX, double minY, double maxX, double maxY, double maxZ) {
    public ObstacleRect(double minX, double minY, double maxX, double maxY) {
      this(minX, minY, maxX, maxY, 1.85);
    }
  }

  /** Kinematic snapshot of a robot interacting with floor game pieces. */
  public record RobotBodyState(
      double xMeters,
      double yMeters,
      double headingRad,
      double vxMps,
      double vyMps,
      double radiusMeters,
      boolean frontIntakeDeployed) {}

  private record ChuteRelease(
      double releaseTimeSec, Translation3d exitPos, Translation3d exitVel) {}

  private static final class PieceBody {
    double x;
    double y;
    double z;
    double vx;
    double vy;
    double vz;
    double roll;
    double pitch;

    PieceBody(double x, double y, double z, double vx, double vy, double vz) {
      this.x = x;
      this.y = y;
      this.z = z;
      this.vx = vx;
      this.vy = vy;
      this.vz = vz;
    }
  }

  private final ArenaGamePiecePhysicsConfig config;
  private final List<ObstacleRect> staticObstacles = new ArrayList<>();
  private final List<PieceBody> pieces = new ArrayList<>();
  private final Deque<ChuteRelease> chuteQueue = new ArrayDeque<>();

  private int bounceCount = 0;
  private int ballCollisionCount = 0;
  private int robotBumpCount = 0;
  private int chuteReturnsReleased = 0;

  public GamePieceArenaPhysicsSim() {
    this(ArenaGamePiecePhysicsConfig.defaults());
  }

  public GamePieceArenaPhysicsSim(ArenaGamePiecePhysicsConfig config) {
    this.config = Objects.requireNonNull(config, "config must not be null");
  }

  public GamePieceArenaPhysicsSim addStaticObstacle(ObstacleRect rect) {
    staticObstacles.add(Objects.requireNonNull(rect, "rect must not be null"));
    return this;
  }

  public void spawnPiece(double x, double y, double z, double vx, double vy, double vz) {
    pieces.add(new PieceBody(x, y, z, vx, vy, vz));
  }

  public void spawnFloorPiece(Translation2d pos) {
    Objects.requireNonNull(pos, "pos must not be null");
    pieces.add(new PieceBody(pos.getX(), pos.getY(), config.radiusMeters(), 0.0, 0.0, 0.0));
  }

  /** Launches a game piece in a 3D parabolic arc from {@code launchPos} to {@code landingPos}. */
  public void launchParabolicArc(
      Translation2d launchPos, double launchHeightMeters, Translation2d landingPos) {
    Objects.requireNonNull(launchPos, "launchPos must not be null");
    Objects.requireNonNull(landingPos, "landingPos must not be null");
    double dist = launchPos.getDistance(landingPos);
    double tof = Math.max(0.50, Math.min(1.20, dist / 5.4));
    double vx = (landingPos.getX() - launchPos.getX()) / tof;
    double vy = (landingPos.getY() - launchPos.getY()) / tof;
    double vz =
        (config.radiusMeters() - launchHeightMeters + 0.5 * config.gravityMps2() * tof * tof)
            / tof;
    pieces.add(new PieceBody(launchPos.getX(), launchPos.getY(), launchHeightMeters, vx, vy, vz));
  }

  /** Queues a scored piece to eject back onto the field after {@code config.chuteDelaySec()}. */
  public void enqueueChuteReturn(
      double nowSec, Translation3d exitPositionMeters, Translation3d exitVelocityMps) {
    Objects.requireNonNull(exitPositionMeters, "exitPositionMeters must not be null");
    Objects.requireNonNull(exitVelocityMps, "exitVelocityMps must not be null");
    chuteQueue.addLast(
        new ChuteRelease(nowSec + config.chuteDelaySec(), exitPositionMeters, exitVelocityMps));
  }

  /** Releases any queued chute returns whose transit delay has elapsed. */
  public int releaseReadyChuteReturns(double nowSec) {
    int released = 0;
    while (!chuteQueue.isEmpty() && chuteQueue.peekFirst().releaseTimeSec() <= nowSec) {
      ChuteRelease r = chuteQueue.removeFirst();
      pieces.add(
          new PieceBody(
              r.exitPos().getX(),
              r.exitPos().getY(),
              r.exitPos().getZ(),
              r.exitVel().getX(),
              r.exitVel().getY(),
              r.exitVel().getZ()));
      chuteReturnsReleased++;
      released++;
    }
    return released;
  }

  /**
   * Consumes up to {@code Math.min(maxCount, footprint.maxPiecesPerTick())} floor pieces touching
   * the robot's directional intake roller footprint. Call before {@link #step(double, List)}.
   */
  public int consumeInIntakeFootprint(
      Pose2d robotPose, IntakeFootprintConfig footprint, int maxCount) {
    Objects.requireNonNull(robotPose, "robotPose must not be null");
    Objects.requireNonNull(footprint, "footprint must not be null");
    int limit = Math.min(maxCount, footprint.maxPiecesPerTick());
    if (limit <= 0 || pieces.isEmpty()) {
      return 0;
    }
    double rx = robotPose.getX();
    double ry = robotPose.getY();
    double cos = Math.cos(robotPose.getRotation().getRadians());
    double sin = Math.sin(robotPose.getRotation().getRadians());

    int consumed = 0;
    for (int i = pieces.size() - 1; i >= 0 && consumed < limit; i--) {
      PieceBody b = pieces.get(i);
      if (b.z > footprint.maxIntakeZMeters()) {
        continue;
      }
      double dx = b.x - rx;
      double dy = b.y - ry;
      double lx = dx * cos + dy * sin;
      double ly = -dx * sin + dy * cos;
      if (lx >= footprint.minLocalXMeters()
          && lx <= footprint.maxLocalXMeters()
          && Math.abs(ly) <= footprint.halfWidthYMeters()) {
        pieces.remove(i);
        consumed++;
      }
    }
    return consumed;
  }

  /** Advances 3D rigid-body physics for all active pieces against walls, obstacles, and robots. */
  public void step(double dtSec, List<RobotBodyState> robots) {
    if (dtSec <= 0.0 || !Double.isFinite(dtSec) || pieces.isEmpty()) {
      return;
    }
    int substeps = config.substepsPerTick();
    double subDt = dtSec / substeps;
    double r = config.radiusMeters();
    double minX = config.fieldOrigin().minWall(config.fieldLengthMeters()) + r;
    double maxX = config.fieldOrigin().maxWall(config.fieldLengthMeters()) - r;
    double minY = config.fieldOrigin().minWall(config.fieldWidthMeters()) + r;
    double maxY = config.fieldOrigin().maxWall(config.fieldWidthMeters()) - r;
    double minBallDist = 2.0 * r;
    double minBallDistSq = minBallDist * minBallDist;
    int count = pieces.size();

    for (int step = 0; step < substeps; step++) {
      for (int i = 0; i < count; i++) {
        PieceBody b = pieces.get(i);
        boolean airborne = b.z > r + 1e-3 || b.vz > 1e-3;
        if (airborne) {
          b.vz -= config.gravityMps2() * subDt;
          double drag = Math.max(0.0, 1.0 - config.airDragPerSec() * subDt);
          b.vx *= drag;
          b.vy *= drag;
          b.vz *= drag;
        } else {
          double speedXy = Math.hypot(b.vx, b.vy);
          if (speedXy > 1e-4) {
            double decel = Math.min(speedXy, config.rollingFrictionMps2() * subDt);
            double scale = (speedXy - decel) / speedXy;
            b.vx *= scale;
            b.vy *= scale;
          } else {
            b.vx = 0.0;
            b.vy = 0.0;
          }
        }

        b.x += b.vx * subDt;
        b.y += b.vy * subDt;
        b.z += b.vz * subDt;

        if (!airborne) {
          b.pitch += (b.vx * subDt) / r;
          b.roll -= (b.vy * subDt) / r;
        }

        if (b.z < r) {
          b.z = r;
          if (b.vz < -0.35) {
            b.vz = -b.vz * config.floorRestitution();
            b.vx *= 0.90;
            b.vy *= 0.90;
            bounceCount++;
          } else {
            b.vz = 0.0;
          }
        }

        if (b.x < minX) {
          b.x = minX;
          b.vx = Math.abs(b.vx) * config.wallRestitution();
          bounceCount++;
        } else if (b.x > maxX) {
          b.x = maxX;
          b.vx = -Math.abs(b.vx) * config.wallRestitution();
          bounceCount++;
        }
        if (b.y < minY) {
          b.y = minY;
          b.vy = Math.abs(b.vy) * config.wallRestitution();
          bounceCount++;
        } else if (b.y > maxY) {
          b.y = maxY;
          b.vy = -Math.abs(b.vy) * config.wallRestitution();
          bounceCount++;
        }

        for (ObstacleRect obs : staticObstacles) {
          if (b.z >= obs.maxZ()) {
            continue;
          }
          double cx = Math.max(obs.minX(), Math.min(obs.maxX(), b.x));
          double cy = Math.max(obs.minY(), Math.min(obs.maxY(), b.y));
          double dx = b.x - cx;
          double dy = b.y - cy;
          double distSq = dx * dx + dy * dy;
          if (distSq < r * r) {
            double nx;
            double ny;
            if (distSq < 1e-10) {
              nx = b.x < 0.5 * (obs.minX() + obs.maxX()) ? -1.0 : 1.0;
              ny = 0.0;
              b.x = nx < 0 ? obs.minX() - r - 0.005 : obs.maxX() + r + 0.005;
            } else {
              double dist = Math.sqrt(distSq);
              nx = dx / dist;
              ny = dy / dist;
              double push = (r - dist) + 0.002;
              b.x += nx * push;
              b.y += ny * push;
            }
            double vn = b.vx * nx + b.vy * ny;
            if (vn < 0.0) {
              b.vx -= (1.0 + config.wallRestitution()) * vn * nx;
              b.vy -= (1.0 + config.wallRestitution()) * vn * ny;
              bounceCount++;
            }
          }
        }
      }

      for (int i = 0; i < count; i++) {
        PieceBody a = pieces.get(i);
        for (int j = i + 1; j < count; j++) {
          PieceBody b = pieces.get(j);
          double dx = b.x - a.x;
          double dy = b.y - a.y;
          double dz = b.z - a.z;
          double distSq = dx * dx + dy * dy + dz * dz;
          if (distSq < minBallDistSq) {
            double dist = Math.sqrt(distSq);
            double nx = dist > 1e-5 ? dx / dist : 1.0;
            double ny = dist > 1e-5 ? dy / dist : 0.0;
            double nz = dist > 1e-5 ? dz / dist : 0.0;
            double overlap = 0.5 * (minBallDist - dist);
            a.x -= nx * overlap;
            a.y -= ny * overlap;
            b.x += nx * overlap;
            b.y += ny * overlap;

            double vn = (b.vx - a.vx) * nx + (b.vy - a.vy) * ny + (b.vz - a.vz) * nz;
            if (vn < 0.0) {
              double impulse = -0.5 * (1.0 + config.ballRestitution()) * vn;
              a.vx -= impulse * nx;
              a.vy -= impulse * ny;
              a.vz -= impulse * nz;
              b.vx += impulse * nx;
              b.vy += impulse * ny;
              b.vz += impulse * nz;
              ballCollisionCount++;
            }
          }
        }
      }

      if (robots != null && !robots.isEmpty()) {
        for (int i = 0; i < count; i++) {
          PieceBody b = pieces.get(i);
          if (b.z > 0.45) {
            continue;
          }
          for (RobotBodyState rob : robots) {
            double bumpR = rob.radiusMeters() + r;
            double dx = b.x - rob.xMeters();
            double dy = b.y - rob.yMeters();
            double distSq = dx * dx + dy * dy;
            if (distSq < bumpR * bumpR) {
              if (rob.frontIntakeDeployed()) {
                double lx = dx * Math.cos(rob.headingRad()) + dy * Math.sin(rob.headingRad());
                if (lx > 0.12) {
                  continue;
                }
              }
              double dist = Math.sqrt(distSq);
              double nx = dist > 1e-5 ? dx / dist : 1.0;
              double ny = dist > 1e-5 ? dy / dist : 0.0;
              double push = (bumpR - dist) + 0.005;
              b.x += nx * push;
              b.y += ny * push;
              double relVn = (b.vx - rob.vxMps()) * nx + (b.vy - rob.vyMps()) * ny;
              if (relVn < 0.5) {
                double kick = (0.65 - relVn) * 0.85;
                b.vx += nx * kick;
                b.vy += ny * kick;
                robotBumpCount++;
              }
            }
          }
        }
      }
    }
  }

  public Pose3d[] getPiecePoses() {
    Pose3d[] out = new Pose3d[pieces.size()];
    for (int i = 0; i < pieces.size(); i++) {
      PieceBody b = pieces.get(i);
      out[i] = new Pose3d(new Translation3d(b.x, b.y, b.z), new Rotation3d(b.roll, b.pitch, 0.0));
    }
    return out;
  }

  public int getActivePieceCount() {
    return pieces.size();
  }

  public int getQueuedChuteCount() {
    return chuteQueue.size();
  }

  public int getBounceCount() {
    return bounceCount;
  }

  public int getBallCollisionCount() {
    return ballCollisionCount;
  }

  public int getRobotBumpCount() {
    return robotBumpCount;
  }

  public int getChuteReturnsReleased() {
    return chuteReturnsReleased;
  }

  public ArenaGamePiecePhysicsConfig getConfig() {
    return config;
  }
}
