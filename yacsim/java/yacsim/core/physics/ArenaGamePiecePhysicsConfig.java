// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import java.util.Objects;

/**
 * Immutable physics parameters for {@link GamePieceArenaPhysicsSim}. Defaults to 2026 REBUILT foam
 * FUEL behavior and supports per-field builder overrides for any season's game piece.
 *
 * <p>The walls follow {@link #fieldOrigin()}: they are at plus and minus half of the field size, or
 * at zero and the full field size for {@link FieldOrigin#BLUE}.
 */
public record ArenaGamePiecePhysicsConfig(
    double radiusMeters,
    double gravityMps2,
    double floorRestitution,
    double wallRestitution,
    double ballRestitution,
    double rollingFrictionMps2,
    double airDragPerSec,
    double chuteDelaySec,
    int substepsPerTick,
    double fieldLengthMeters,
    double fieldWidthMeters,
    FieldOrigin fieldOrigin) {

  public static final double DEFAULT_RADIUS_METERS = 0.075;
  public static final double DEFAULT_GRAVITY_MPS2 = 9.81;
  public static final double DEFAULT_FLOOR_RESTITUTION = 0.56;
  public static final double DEFAULT_WALL_RESTITUTION = 0.60;
  public static final double DEFAULT_BALL_RESTITUTION = 0.55;
  public static final double DEFAULT_ROLLING_FRICTION_MPS2 = 0.95;
  public static final double DEFAULT_AIR_DRAG_PER_SEC = 0.16;
  public static final double DEFAULT_CHUTE_DELAY_SEC = 2.0;
  public static final int DEFAULT_SUBSTEPS_PER_TICK = 2;
  public static final double DEFAULT_FIELD_LENGTH_METERS = 16.54;
  public static final double DEFAULT_FIELD_WIDTH_METERS = 8.21;

  public ArenaGamePiecePhysicsConfig {
    if (!Double.isFinite(radiusMeters) || radiusMeters <= 0.0) {
      throw new IllegalArgumentException("radiusMeters must be positive");
    }
    if (!Double.isFinite(gravityMps2) || gravityMps2 <= 0.0) {
      throw new IllegalArgumentException("gravityMps2 must be positive");
    }
    if (!Double.isFinite(floorRestitution) || floorRestitution < 0.0 || floorRestitution > 1.0) {
      throw new IllegalArgumentException("floorRestitution must be in [0, 1]");
    }
    if (!Double.isFinite(wallRestitution) || wallRestitution < 0.0 || wallRestitution > 1.0) {
      throw new IllegalArgumentException("wallRestitution must be in [0, 1]");
    }
    if (!Double.isFinite(ballRestitution) || ballRestitution < 0.0 || ballRestitution > 1.0) {
      throw new IllegalArgumentException("ballRestitution must be in [0, 1]");
    }
    if (!Double.isFinite(rollingFrictionMps2) || rollingFrictionMps2 < 0.0) {
      throw new IllegalArgumentException("rollingFrictionMps2 must be >= 0");
    }
    if (!Double.isFinite(airDragPerSec) || airDragPerSec < 0.0) {
      throw new IllegalArgumentException("airDragPerSec must be >= 0");
    }
    if (!Double.isFinite(chuteDelaySec) || chuteDelaySec < 0.0) {
      throw new IllegalArgumentException("chuteDelaySec must be >= 0");
    }
    if (substepsPerTick <= 0) {
      throw new IllegalArgumentException("substepsPerTick must be positive");
    }
    if (!Double.isFinite(fieldLengthMeters) || fieldLengthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldLengthMeters must be positive");
    }
    if (!Double.isFinite(fieldWidthMeters) || fieldWidthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldWidthMeters must be positive");
    }
    Objects.requireNonNull(fieldOrigin, "fieldOrigin must not be null");
  }

  /** Creates a config with the default origin, {@link FieldOrigin#CENTER_RED}. */
  public ArenaGamePiecePhysicsConfig(
      double radiusMeters,
      double gravityMps2,
      double floorRestitution,
      double wallRestitution,
      double ballRestitution,
      double rollingFrictionMps2,
      double airDragPerSec,
      double chuteDelaySec,
      int substepsPerTick,
      double fieldLengthMeters,
      double fieldWidthMeters) {
    this(
        radiusMeters,
        gravityMps2,
        floorRestitution,
        wallRestitution,
        ballRestitution,
        rollingFrictionMps2,
        airDragPerSec,
        chuteDelaySec,
        substepsPerTick,
        fieldLengthMeters,
        fieldWidthMeters,
        FieldOrigin.CENTER_RED);
  }

  public static ArenaGamePiecePhysicsConfig defaults() {
    return builder().build();
  }

  public static Builder builder() {
    return new Builder();
  }

  public Builder toBuilder() {
    return new Builder()
        .radiusMeters(radiusMeters)
        .gravityMps2(gravityMps2)
        .floorRestitution(floorRestitution)
        .wallRestitution(wallRestitution)
        .ballRestitution(ballRestitution)
        .rollingFrictionMps2(rollingFrictionMps2)
        .airDragPerSec(airDragPerSec)
        .chuteDelaySec(chuteDelaySec)
        .substepsPerTick(substepsPerTick)
        .fieldLengthMeters(fieldLengthMeters)
        .fieldWidthMeters(fieldWidthMeters)
        .fieldOrigin(fieldOrigin);
  }

  public static final class Builder {
    private double radiusMeters = DEFAULT_RADIUS_METERS;
    private double gravityMps2 = DEFAULT_GRAVITY_MPS2;
    private double floorRestitution = DEFAULT_FLOOR_RESTITUTION;
    private double wallRestitution = DEFAULT_WALL_RESTITUTION;
    private double ballRestitution = DEFAULT_BALL_RESTITUTION;
    private double rollingFrictionMps2 = DEFAULT_ROLLING_FRICTION_MPS2;
    private double airDragPerSec = DEFAULT_AIR_DRAG_PER_SEC;
    private double chuteDelaySec = DEFAULT_CHUTE_DELAY_SEC;
    private int substepsPerTick = DEFAULT_SUBSTEPS_PER_TICK;
    private double fieldLengthMeters = DEFAULT_FIELD_LENGTH_METERS;
    private double fieldWidthMeters = DEFAULT_FIELD_WIDTH_METERS;
    private FieldOrigin fieldOrigin = FieldOrigin.CENTER_RED;

    private Builder() {}

    public Builder radiusMeters(double v) {
      this.radiusMeters = v;
      return this;
    }

    public Builder gravityMps2(double v) {
      this.gravityMps2 = v;
      return this;
    }

    public Builder floorRestitution(double v) {
      this.floorRestitution = v;
      return this;
    }

    public Builder wallRestitution(double v) {
      this.wallRestitution = v;
      return this;
    }

    public Builder ballRestitution(double v) {
      this.ballRestitution = v;
      return this;
    }

    public Builder rollingFrictionMps2(double v) {
      this.rollingFrictionMps2 = v;
      return this;
    }

    public Builder airDragPerSec(double v) {
      this.airDragPerSec = v;
      return this;
    }

    public Builder chuteDelaySec(double v) {
      this.chuteDelaySec = v;
      return this;
    }

    public Builder substepsPerTick(int v) {
      this.substepsPerTick = v;
      return this;
    }

    public Builder fieldLengthMeters(double v) {
      this.fieldLengthMeters = v;
      return this;
    }

    public Builder fieldWidthMeters(double v) {
      this.fieldWidthMeters = v;
      return this;
    }

    /**
     * Sets the origin of all field positions. The default is {@link FieldOrigin#CENTER_RED}. Use
     * {@link FieldOrigin#BLUE} for positions measured from the blue corner, as in 2026.
     */
    public Builder fieldOrigin(FieldOrigin v) {
      this.fieldOrigin = v;
      return this;
    }

    public ArenaGamePiecePhysicsConfig build() {
      return new ArenaGamePiecePhysicsConfig(
          radiusMeters,
          gravityMps2,
          floorRestitution,
          wallRestitution,
          ballRestitution,
          rollingFrictionMps2,
          airDragPerSec,
          chuteDelaySec,
          substepsPerTick,
          fieldLengthMeters,
          fieldWidthMeters,
          fieldOrigin);
    }
  }
}
