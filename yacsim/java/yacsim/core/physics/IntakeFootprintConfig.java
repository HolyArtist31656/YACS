// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

/**
 * Immutable robot-frame directional intake roller catch box. Defaults to a front-mounted wide
 * roller ({@code x_local in [0.18, 0.82] m, |y_local| <= 0.45 m, z <= 0.28 m}, up to 3 pieces per
 * tick) and supports builder overrides for side, rear, or narrow intakes.
 */
public record IntakeFootprintConfig(
    double minLocalXMeters,
    double maxLocalXMeters,
    double halfWidthYMeters,
    double maxIntakeZMeters,
    int maxPiecesPerTick) {

  public static final double DEFAULT_MIN_LOCAL_X_METERS = 0.18;
  public static final double DEFAULT_MAX_LOCAL_X_METERS = 0.82;
  public static final double DEFAULT_HALF_WIDTH_Y_METERS = 0.45;
  public static final double DEFAULT_MAX_INTAKE_Z_METERS = 0.28;
  public static final int DEFAULT_MAX_PIECES_PER_TICK = 3;

  public IntakeFootprintConfig {
    if (!Double.isFinite(minLocalXMeters)
        || !Double.isFinite(maxLocalXMeters)
        || minLocalXMeters >= maxLocalXMeters) {
      throw new IllegalArgumentException("Require finite minLocalXMeters < maxLocalXMeters");
    }
    if (!Double.isFinite(halfWidthYMeters) || halfWidthYMeters <= 0.0) {
      throw new IllegalArgumentException("halfWidthYMeters must be positive");
    }
    if (!Double.isFinite(maxIntakeZMeters) || maxIntakeZMeters <= 0.0) {
      throw new IllegalArgumentException("maxIntakeZMeters must be positive");
    }
    if (maxPiecesPerTick <= 0) {
      throw new IllegalArgumentException("maxPiecesPerTick must be positive");
    }
  }

  public static IntakeFootprintConfig defaults() {
    return builder().build();
  }

  public static Builder builder() {
    return new Builder();
  }

  public Builder toBuilder() {
    return new Builder()
        .minLocalXMeters(minLocalXMeters)
        .maxLocalXMeters(maxLocalXMeters)
        .halfWidthYMeters(halfWidthYMeters)
        .maxIntakeZMeters(maxIntakeZMeters)
        .maxPiecesPerTick(maxPiecesPerTick);
  }

  public static final class Builder {
    private double minLocalXMeters = DEFAULT_MIN_LOCAL_X_METERS;
    private double maxLocalXMeters = DEFAULT_MAX_LOCAL_X_METERS;
    private double halfWidthYMeters = DEFAULT_HALF_WIDTH_Y_METERS;
    private double maxIntakeZMeters = DEFAULT_MAX_INTAKE_Z_METERS;
    private int maxPiecesPerTick = DEFAULT_MAX_PIECES_PER_TICK;

    private Builder() {}

    public Builder minLocalXMeters(double v) {
      this.minLocalXMeters = v;
      return this;
    }

    public Builder maxLocalXMeters(double v) {
      this.maxLocalXMeters = v;
      return this;
    }

    public Builder halfWidthYMeters(double v) {
      this.halfWidthYMeters = v;
      return this;
    }

    public Builder maxIntakeZMeters(double v) {
      this.maxIntakeZMeters = v;
      return this;
    }

    public Builder maxPiecesPerTick(int v) {
      this.maxPiecesPerTick = v;
      return this;
    }

    public IntakeFootprintConfig build() {
      return new IntakeFootprintConfig(
          minLocalXMeters, maxLocalXMeters, halfWidthYMeters, maxIntakeZMeters, maxPiecesPerTick);
    }
  }
}
