// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.ballistics;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.physics.BoundingBox3d;
import yacsim.core.physics.FieldOrigin;
import yacsim.core.physics.ObbCollisionDetector;

/**
 * Zero-dependency pure-Java 4th-order Runge-Kutta (RK4) 3D projectile physics simulator with
 * gravity, quadratic aerodynamic drag, Magnus spin lift, optional buoyancy/added-mass/spin-decay
 * corrections at {@code 0.001 s} sub-steps, floor bounce/stop, and 3D OBB collision against {@link
 * FieldObstacle3d} obstacles and scoring targets.
 *
 * <p>Designed to pair directly with YAECE's Shoot-on-the-Move (SOTM) solver, {@link
 * BallisticCalibrationFitter}, and {@link TrajectoryArcPublisher} for live AdvantageScope 3D Field
 * visualization.
 *
 * <p>The simulator has no walls of its own and works with any {@link FieldOrigin}. Launch
 * positions, velocities, spins and obstacles only have to use the same one. {@link
 * FieldObstacle3d#loadFieldManifest(java.nio.file.Path)} returns {@link FieldOrigin#CENTER_RED}.
 */
public final class ProjectilePhysicsSim {
  private static final int DEFAULT_MAX_ACTIVE = 32;
  private static final double FLOOR_STOP_VZ_MPS = 0.25;

  /**
   * Captured landing observation when a simulated projectile crosses a target elevation plane while
   * descending.
   *
   * @param landingPositionMeters Field-frame 3D crossing point in meters.
   * @param horizontalRangeMeters Horizontal distance traveled from launch X/Y to landingX/Y in
   *     meters.
   * @param timeOfFlightSeconds Elapsed time from launch to target-plane crossing in seconds.
   * @param entryAngleRad Positive downward entry angle below horizontal in radians ({@code
   *     atan2(-vz, hypot(vx, vy))}).
   * @param impactSpeedMps Total linear speed at crossing in m/s.
   */
  public record LandingObservation(
      Translation3d landingPositionMeters,
      double horizontalRangeMeters,
      double timeOfFlightSeconds,
      double entryAngleRad,
      double impactSpeedMps) {}

  private final List<FieldObstacle3d> obstacles = new ArrayList<>();
  private final List<ProjectileState> projectiles = new ArrayList<>();
  private int nextId = 1;
  private int totalScoredCount = 0;
  private int maxActiveProjectiles = DEFAULT_MAX_ACTIVE;
  private double maxLifetimeSeconds = 6.0;
  private AerodynamicCorrectionConfig aeroConfig = AerodynamicCorrectionConfig.disabled();

  /** Creates an empty projectile physics simulator with baseline RK4 settings. */
  public ProjectilePhysicsSim() {}

  /**
   * Configures optional buoyancy, added-mass, spin-decay, and fine RK4 sub-stepping corrections.
   *
   * @param config Aerodynamic correction settings (non-null).
   * @return This simulator for chaining.
   */
  public ProjectilePhysicsSim withAerodynamicCorrections(AerodynamicCorrectionConfig config) {
    this.aeroConfig = Objects.requireNonNull(config, "config");
    return this;
  }

  /** @return Current {@link AerodynamicCorrectionConfig}. */
  public AerodynamicCorrectionConfig getAerodynamicCorrections() {
    return aeroConfig;
  }

  /**
   * Registers a static 3D field obstacle or scoring target volume.
   *
   * @param obstacle Obstacle or scoring target.
   * @return This simulator for chaining.
   */
  public ProjectilePhysicsSim addObstacle(FieldObstacle3d obstacle) {
    obstacles.add(Objects.requireNonNull(obstacle, "obstacle"));
    return this;
  }

  /**
   * Registers multiple field obstacles or scoring targets (for example loaded from {@link
   * FieldObstacle3d#loadFieldManifest}).
   *
   * @param list Obstacles to add.
   * @return This simulator for chaining.
   */
  public ProjectilePhysicsSim addObstacles(List<FieldObstacle3d> list) {
    Objects.requireNonNull(list, "list");
    for (FieldObstacle3d obs : list) {
      addObstacle(obs);
    }
    return this;
  }

  /**
   * Configures the maximum number of retained projectiles in memory (oldest settled/inactive
   * entries are evicted first when exceeded to keep SystemCore memory bounded without losing
   * historical {@link #getScoredCount()} totals).
   *
   * @param maxActive Positive cap (default {@code 32}).
   * @return This simulator for chaining.
   */
  public ProjectilePhysicsSim withMaxActiveProjectiles(int maxActive) {
    if (maxActive <= 0) {
      throw new IllegalArgumentException("maxActive must be positive.");
    }
    this.maxActiveProjectiles = maxActive;
    return this;
  }

  /**
   * Configures the maximum flight lifetime before an airborne projectile is retired.
   *
   * @param maxLifetimeSeconds Positive lifetime in seconds (default {@code 6.0}).
   * @return This simulator for chaining.
   */
  public ProjectilePhysicsSim withMaxLifetimeSeconds(double maxLifetimeSeconds) {
    if (maxLifetimeSeconds <= 0.0) {
      throw new IllegalArgumentException("maxLifetimeSeconds must be positive.");
    }
    this.maxLifetimeSeconds = maxLifetimeSeconds;
    return this;
  }

  /**
   * Spawns a new airborne projectile at {@code launchPositionMeters} with initial field-frame
   * velocity and optional spin vector.
   *
   * @param spec Physical projectile specification.
   * @param launchPositionMeters Launch position in field-frame meters.
   * @param initialVelocityMps Initial field-frame velocity in m/s (include robot velocity for
   *     Shoot-on-the-Move!).
   * @param spinRadPerSec Angular spin vector in rad/s (pass {@code new Translation3d()} for zero
   *     spin).
   * @return Spawned {@link ProjectileState}.
   */
  public ProjectileState launch(
      ProjectileSpec spec,
      Translation3d launchPositionMeters,
      Translation3d initialVelocityMps,
      Translation3d spinRadPerSec) {
    Objects.requireNonNull(spec, "spec");
    Objects.requireNonNull(launchPositionMeters, "launchPositionMeters");
    Objects.requireNonNull(initialVelocityMps, "initialVelocityMps");
    Translation3d spin = spinRadPerSec == null ? new Translation3d() : spinRadPerSec;
    ProjectileState state =
        new ProjectileState(
            nextId++,
            spec,
            launchPositionMeters,
            initialVelocityMps,
            spin,
            0.0,
            true,
            false,
            Optional.empty());
    projectiles.add(state);
    while (projectiles.size() > maxActiveProjectiles) {
      int evictIdx = findOldestInactiveIndex();
      projectiles.remove(evictIdx >= 0 ? evictIdx : 0);
    }
    return state;
  }

  private int findOldestInactiveIndex() {
    for (int i = 0; i < projectiles.size(); i++) {
      if (!projectiles.get(i).active()) {
        return i;
      }
    }
    return -1;
  }

  /**
   * Advances all active projectiles by {@code dtSeconds} using 4th-order Runge-Kutta (RK4)
   * integration and evaluates floor and 3D OBB field obstacle/target collisions.
   *
   * @param dtSeconds Timestep in seconds (for example {@code 0.02}).
   */
  public void step(double dtSeconds) {
    if (dtSeconds <= 0.0 || !Double.isFinite(dtSeconds)) {
      return;
    }
    for (int i = 0; i < projectiles.size(); i++) {
      ProjectileState cur = projectiles.get(i);
      if (!cur.active()) {
        continue;
      }
      ProjectileState next = integrateWithSubsteps(cur, dtSeconds);
      if (!cur.scored() && next.scored()) {
        totalScoredCount++;
      }
      projectiles.set(i, next);
    }
  }

  /**
   * Computes a predicted trajectory arc (as field-frame {@link Pose3d} samples) for live
   * AdvantageScope aim-arc visualization without mutating active projectiles.
   *
   * @param spec Projectile specification.
   * @param launchPositionMeters Launch position in meters.
   * @param initialVelocityMps Initial field-frame velocity in m/s.
   * @param spinRadPerSec Spin vector in rad/s.
   * @param dtSeconds Sample interval in seconds (for example {@code 0.04}).
   * @param maxSteps Maximum number of trajectory points.
   * @return Immutable list of {@link Pose3d} points along the predicted arc.
   */
  public List<Pose3d> predictArc(
      ProjectileSpec spec,
      Translation3d launchPositionMeters,
      Translation3d initialVelocityMps,
      Translation3d spinRadPerSec,
      double dtSeconds,
      int maxSteps) {
    Objects.requireNonNull(spec, "spec");
    Objects.requireNonNull(launchPositionMeters, "launchPositionMeters");
    Objects.requireNonNull(initialVelocityMps, "initialVelocityMps");
    if (dtSeconds <= 0.0 || maxSteps <= 0) {
      return List.of();
    }
    Translation3d spin = spinRadPerSec == null ? new Translation3d() : spinRadPerSec;
    ProjectileState cur =
        new ProjectileState(
            0,
            spec,
            launchPositionMeters,
            initialVelocityMps,
            spin,
            0.0,
            true,
            false,
            Optional.empty());
    List<Pose3d> arc = new ArrayList<>(maxSteps + 1);
    arc.add(cur.toPose3d());
    for (int step = 0; step < maxSteps && cur.active(); step++) {
      cur = integrateWithSubsteps(cur, dtSeconds);
      arc.add(cur.toPose3d());
    }
    return List.copyOf(arc);
  }

  /**
   * Simulates a single projectile without mutating simulator state and captures the exact
   * descending crossing through {@code targetHeightMeters} via linear sub-step interpolation.
   *
   * @param spec Projectile specification.
   * @param launchPositionMeters Launch position in meters.
   * @param initialVelocityMps Initial field-frame velocity in m/s.
   * @param spinRadPerSec Initial angular spin vector in rad/s.
   * @param targetHeightMeters Target plane elevation Z in meters.
   * @param dtSeconds Integration step size in seconds (for example {@code 0.001}).
   * @param maxSeconds Maximum flight duration to simulate in seconds.
   * @return {@link LandingObservation} if the projectile descends through {@code targetHeightMeters},
   *     otherwise empty.
   */
  public Optional<LandingObservation> simulateToLanding(
      ProjectileSpec spec,
      Translation3d launchPositionMeters,
      Translation3d initialVelocityMps,
      Translation3d spinRadPerSec,
      double targetHeightMeters,
      double dtSeconds,
      double maxSeconds) {
    Objects.requireNonNull(spec, "spec");
    Objects.requireNonNull(launchPositionMeters, "launchPositionMeters");
    Objects.requireNonNull(initialVelocityMps, "initialVelocityMps");
    if (dtSeconds <= 0.0 || maxSeconds <= 0.0 || !Double.isFinite(targetHeightMeters)) {
      return Optional.empty();
    }
    Translation3d spin = spinRadPerSec == null ? new Translation3d() : spinRadPerSec;
    double px = launchPositionMeters.getX();
    double py = launchPositionMeters.getY();
    double pz = launchPositionMeters.getZ();
    double vx = initialVelocityMps.getX();
    double vy = initialVelocityMps.getY();
    double vz = initialVelocityMps.getZ();
    double wx = spin.getX();
    double wy = spin.getY();
    double wz = spin.getZ();

    double h = dtSeconds;
    if (aeroConfig.maxInternalSubstepSeconds() > 0.0 && h > aeroConfig.maxInternalSubstepSeconds()) {
      int substeps = (int) Math.ceil(h / aeroConfig.maxInternalSubstepSeconds());
      h = dtSeconds / substeps;
    }
    double decayRate = aeroConfig.spinDecayRatePerSec();
    double halfDecay = decayRate > 0.0 ? Math.exp(-decayRate * 0.5 * h) : 1.0;
    double fullDecay = decayRate > 0.0 ? Math.exp(-decayRate * h) : 1.0;

    double t = 0.0;
    int maxSteps = (int) Math.ceil(maxSeconds / h);
    double floorZ = Math.min(spec.radiusMeters(), targetHeightMeters - 0.05);

    for (int i = 0; i < maxSteps; i++) {
      double prevX = px;
      double prevY = py;
      double prevZ = pz;
      double prevVx = vx;
      double prevVy = vy;
      double prevVz = vz;
      double prevT = t;

      double wxMid = wx * halfDecay;
      double wyMid = wy * halfDecay;
      double wzMid = wz * halfDecay;
      double wxEnd = wx * fullDecay;
      double wyEnd = wy * fullDecay;
      double wzEnd = wz * fullDecay;

      double[] a1 = acceleration(spec, aeroConfig, vx, vy, vz, wx, wy, wz);
      double vx2 = vx + 0.5 * h * a1[0];
      double vy2 = vy + 0.5 * h * a1[1];
      double vz2 = vz + 0.5 * h * a1[2];

      double[] a2 = acceleration(spec, aeroConfig, vx2, vy2, vz2, wxMid, wyMid, wzMid);
      double vx3 = vx + 0.5 * h * a2[0];
      double vy3 = vy + 0.5 * h * a2[1];
      double vz3 = vz + 0.5 * h * a2[2];

      double[] a3 = acceleration(spec, aeroConfig, vx3, vy3, vz3, wxMid, wyMid, wzMid);
      double vx4 = vx + h * a3[0];
      double vy4 = vy + h * a3[1];
      double vz4 = vz + h * a3[2];

      double[] a4 = acceleration(spec, aeroConfig, vx4, vy4, vz4, wxEnd, wyEnd, wzEnd);

      px += (h / 6.0) * (vx + 2.0 * vx2 + 2.0 * vx3 + vx4);
      py += (h / 6.0) * (vy + 2.0 * vy2 + 2.0 * vy3 + vy4);
      pz += (h / 6.0) * (vz + 2.0 * vz2 + 2.0 * vz3 + vz4);

      vx += (h / 6.0) * (a1[0] + 2.0 * a2[0] + 2.0 * a3[0] + a4[0]);
      vy += (h / 6.0) * (a1[1] + 2.0 * a2[1] + 2.0 * a3[1] + a4[1]);
      vz += (h / 6.0) * (a1[2] + 2.0 * a2[2] + 2.0 * a3[2] + a4[2]);

      wx = wxEnd;
      wy = wyEnd;
      wz = wzEnd;
      t += h;

      if (prevZ >= targetHeightMeters && pz <= targetHeightMeters && (vz < 0.0 || prevVz < 0.0)) {
        double dz = prevZ - pz;
        double alpha =
            dz > 1e-9 ? Math.max(0.0, Math.min(1.0, (prevZ - targetHeightMeters) / dz)) : 1.0;
        double cx = prevX + alpha * (px - prevX);
        double cy = prevY + alpha * (py - prevY);
        double cvx = prevVx + alpha * (vx - prevVx);
        double cvy = prevVy + alpha * (vy - prevVy);
        double cvz = prevVz + alpha * (vz - prevVz);
        double ct = prevT + alpha * h;
        double range =
            Math.hypot(cx - launchPositionMeters.getX(), cy - launchPositionMeters.getY());
        double horizSpeed = Math.hypot(cvx, cvy);
        double entryAngle = Math.atan2(-cvz, Math.max(1e-9, horizSpeed));
        double impactSpeed = Math.hypot(horizSpeed, cvz);
        return Optional.of(
            new LandingObservation(
                new Translation3d(cx, cy, targetHeightMeters),
                range,
                ct,
                entryAngle,
                impactSpeed));
      }

      if (pz < floorZ && vz <= 0.0) {
        return Optional.empty();
      }
    }
    return Optional.empty();
  }

  /** @return Immutable snapshot of all tracked projectiles (active and recently finished). */
  public List<ProjectileState> getProjectiles() {
    return List.copyOf(projectiles);
  }

  /** @return Field-frame {@link Pose3d} array of all currently active projectiles for NT4/DataLog. */
  public Pose3d[] getActiveProjectilePoses() {
    List<Pose3d> active = new ArrayList<>();
    for (ProjectileState p : projectiles) {
      if (p.active()) {
        active.add(p.toPose3d());
      }
    }
    return active.toArray(new Pose3d[0]);
  }

  /** @return Cumulative count of all projectiles that have intersected a scoring target. */
  public int getScoredCount() {
    return totalScoredCount;
  }

  /** Clears all tracked projectiles and resets cumulative scored count. */
  public void clearProjectiles() {
    projectiles.clear();
    totalScoredCount = 0;
  }

  private ProjectileState integrateWithSubsteps(ProjectileState s, double dt) {
    double maxSub = aeroConfig.maxInternalSubstepSeconds();
    if (maxSub <= 0.0 || dt <= maxSub) {
      return integrateOne(s, dt);
    }
    int steps = Math.max(1, (int) Math.ceil(dt / maxSub));
    double h = dt / steps;
    ProjectileState cur = s;
    for (int i = 0; i < steps && cur.active(); i++) {
      cur = integrateOne(cur, h);
    }
    return cur;
  }

  private ProjectileState integrateOne(ProjectileState s, double dt) {
    ProjectileSpec spec = s.spec();
    double px = s.positionMeters().getX();
    double py = s.positionMeters().getY();
    double pz = s.positionMeters().getZ();
    double vx = s.velocityMps().getX();
    double vy = s.velocityMps().getY();
    double vz = s.velocityMps().getZ();
    double wx = s.spinRadPerSec().getX();
    double wy = s.spinRadPerSec().getY();
    double wz = s.spinRadPerSec().getZ();

    double decayRate = aeroConfig.spinDecayRatePerSec();
    double halfDecay = decayRate > 0.0 ? Math.exp(-0.5 * decayRate * dt) : 1.0;
    double fullDecay = decayRate > 0.0 ? Math.exp(-decayRate * dt) : 1.0;
    double wxHalf = wx * halfDecay;
    double wyHalf = wy * halfDecay;
    double wzHalf = wz * halfDecay;
    double wxEnd = wx * fullDecay;
    double wyEnd = wy * fullDecay;
    double wzEnd = wz * fullDecay;

    double[] scratch = new double[3];
    computeAcceleration(spec, aeroConfig, vx, vy, vz, wx, wy, wz, scratch);
    double a1x = scratch[0];
    double a1y = scratch[1];
    double a1z = scratch[2];
    double vx2 = vx + 0.5 * dt * a1x;
    double vy2 = vy + 0.5 * dt * a1y;
    double vz2 = vz + 0.5 * dt * a1z;

    computeAcceleration(spec, aeroConfig, vx2, vy2, vz2, wxHalf, wyHalf, wzHalf, scratch);
    double a2x = scratch[0];
    double a2y = scratch[1];
    double a2z = scratch[2];
    double vx3 = vx + 0.5 * dt * a2x;
    double vy3 = vy + 0.5 * dt * a2y;
    double vz3 = vz + 0.5 * dt * a2z;

    computeAcceleration(spec, aeroConfig, vx3, vy3, vz3, wxHalf, wyHalf, wzHalf, scratch);
    double a3x = scratch[0];
    double a3y = scratch[1];
    double a3z = scratch[2];
    double vx4 = vx + dt * a3x;
    double vy4 = vy + dt * a3y;
    double vz4 = vz + dt * a3z;

    computeAcceleration(spec, aeroConfig, vx4, vy4, vz4, wxEnd, wyEnd, wzEnd, scratch);
    double a4x = scratch[0];
    double a4y = scratch[1];
    double a4z = scratch[2];

    double nx = px + (dt / 6.0) * (vx + 2.0 * vx2 + 2.0 * vx3 + vx4);
    double ny = py + (dt / 6.0) * (vy + 2.0 * vy2 + 2.0 * vy3 + vy4);
    double nz = pz + (dt / 6.0) * (vz + 2.0 * vz2 + 2.0 * vz3 + vz4);

    double nvx = vx + (dt / 6.0) * (a1x + 2.0 * a2x + 2.0 * a3x + a4x);
    double nvy = vy + (dt / 6.0) * (a1y + 2.0 * a2y + 2.0 * a3y + a4y);
    double nvz = vz + (dt / 6.0) * (a1z + 2.0 * a2z + 2.0 * a3z + a4z);

    Translation3d nextSpin =
        decayRate > 0.0 ? new Translation3d(wxEnd, wyEnd, wzEnd) : s.spinRadPerSec();

    double nextAge = s.ageSeconds() + dt;
    boolean active = nextAge < maxLifetimeSeconds;
    boolean scored = false;
    Optional<String> hitName = Optional.empty();

    double r = spec.radiusMeters();
    if (!obstacles.isEmpty()) {
      BoundingBox3d projBox = new BoundingBox3d(-r, -r, -r, r, r, r);
      Pose3d projPose = new Pose3d(new Translation3d(nx, ny, nz), new Rotation3d());
      for (FieldObstacle3d obs : obstacles) {
        if (ObbCollisionDetector.testObbCollision(projBox, projPose, obs.localBounds(), obs.pose())
            .isPresent()) {
          active = false;
          scored = obs.scoringTarget();
          hitName = Optional.of(obs.name());
          break;
        }
      }
    }

    if (active && nz <= r) {
      nz = r;
      if (spec.restitution() > 0.0 && Math.abs(nvz) > FLOOR_STOP_VZ_MPS) {
        nvz = Math.abs(nvz) * spec.restitution();
        nvx *= 0.85;
        nvy *= 0.85;
      } else {
        nvz = 0.0;
        active = false;
        hitName = Optional.of("Floor");
      }
    }

    return new ProjectileState(
        s.id(),
        spec,
        new Translation3d(nx, ny, nz),
        new Translation3d(nvx, nvy, nvz),
        nextSpin,
        nextAge,
        active,
        scored,
        hitName);
  }

  private static double[] acceleration(
      ProjectileSpec spec,
      AerodynamicCorrectionConfig aero,
      double vx,
      double vy,
      double vz,
      double wx,
      double wy,
      double wz) {
    double[] out = new double[3];
    computeAcceleration(spec, aero, vx, vy, vz, wx, wy, wz, out);
    return out;
  }

  private static void computeAcceleration(
      ProjectileSpec spec,
      AerodynamicCorrectionConfig aero,
      double vx,
      double vy,
      double vz,
      double wx,
      double wy,
      double wz,
      double[] out) {
    double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
    double invEffMass = 1.0 / aero.effectiveMassKg(spec);
    double ax = 0.0;
    double ay = 0.0;
    double az = (-spec.massKg() * spec.gravityMps2() + aero.buoyancyForceNewtons(spec)) * invEffMass;

    if (speed > 1e-6 && spec.airDensityKgPerM3() > 0.0) {
      double area = spec.crossSectionAreaM2();
      if (spec.dragCoefficient() > 0.0) {
        double dragFactor =
            -0.5 * spec.airDensityKgPerM3() * spec.dragCoefficient() * area * speed * invEffMass;
        ax += dragFactor * vx;
        ay += dragFactor * vy;
        az += dragFactor * vz;
      }
      double spinMag = Math.sqrt(wx * wx + wy * wy + wz * wz);
      if (spec.magnusLiftCoefficient() > 0.0 && spinMag > 1e-6) {
        double cx = wy * vz - wz * vy;
        double cy = wz * vx - wx * vz;
        double cz = wx * vy - wy * vx;
        double magnusFactor =
            0.5
                * spec.airDensityKgPerM3()
                * spec.magnusLiftCoefficient()
                * area
                * spec.radiusMeters()
                * invEffMass;
        ax += magnusFactor * cx;
        ay += magnusFactor * cy;
        az += magnusFactor * cz;
      }
    }
    out[0] = ax;
    out[1] = ay;
    out[2] = az;
  }
}
