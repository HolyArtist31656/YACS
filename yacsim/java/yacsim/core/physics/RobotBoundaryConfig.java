// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import java.util.Objects;
import org.wpilib.math.geometry.Translation2d;

/**
 * Immutable chassis bumper boundary and multi-robot rigid-body spacing configuration. Enforces
 * exact 4-corner heading-rotated wall clamping (including live front mechanism extension) and
 * iterative pairwise robot separation with tangential sliding.
 *
 * <p>All robot positions use {@link #fieldOrigin()}, which is {@link FieldOrigin#CENTER_RED} by
 * default.
 */
public record RobotBoundaryConfig(
    double bumperLengthMeters,
    double bumperWidthMeters,
    double wallPaddingMeters,
    double minRobotSpacingMeters,
    double fieldLengthMeters,
    double fieldWidthMeters,
    FieldOrigin fieldOrigin) {

  public static final double DEFAULT_BUMPER_LENGTH_METERS = 0.8382; // 33.0 in
  public static final double DEFAULT_BUMPER_WIDTH_METERS = 0.8636; // 34.0 in
  public static final double DEFAULT_WALL_PADDING_METERS = 0.015;
  public static final double DEFAULT_MIN_ROBOT_SPACING_METERS = 0.90;
  public static final double DEFAULT_FIELD_LENGTH_METERS = 16.54;
  public static final double DEFAULT_FIELD_WIDTH_METERS = 8.07;

  public RobotBoundaryConfig {
    if (!Double.isFinite(bumperLengthMeters) || bumperLengthMeters <= 0.0) {
      throw new IllegalArgumentException("bumperLengthMeters must be positive");
    }
    if (!Double.isFinite(bumperWidthMeters) || bumperWidthMeters <= 0.0) {
      throw new IllegalArgumentException("bumperWidthMeters must be positive");
    }
    if (!Double.isFinite(wallPaddingMeters) || wallPaddingMeters < 0.0) {
      throw new IllegalArgumentException("wallPaddingMeters must be >= 0");
    }
    if (!Double.isFinite(minRobotSpacingMeters) || minRobotSpacingMeters <= 0.0) {
      throw new IllegalArgumentException("minRobotSpacingMeters must be positive");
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
  public RobotBoundaryConfig(
      double bumperLengthMeters,
      double bumperWidthMeters,
      double wallPaddingMeters,
      double minRobotSpacingMeters,
      double fieldLengthMeters,
      double fieldWidthMeters) {
    this(
        bumperLengthMeters,
        bumperWidthMeters,
        wallPaddingMeters,
        minRobotSpacingMeters,
        fieldLengthMeters,
        fieldWidthMeters,
        FieldOrigin.CENTER_RED);
  }

  public static RobotBoundaryConfig defaults() {
    return builder().build();
  }

  public static Builder builder() {
    return new Builder();
  }

  public Builder toBuilder() {
    return new Builder()
        .bumperLengthMeters(bumperLengthMeters)
        .bumperWidthMeters(bumperWidthMeters)
        .wallPaddingMeters(wallPaddingMeters)
        .minRobotSpacingMeters(minRobotSpacingMeters)
        .fieldLengthMeters(fieldLengthMeters)
        .fieldWidthMeters(fieldWidthMeters)
        .fieldOrigin(fieldOrigin);
  }

  /**
   * Clamps a robot's center so all 4 heading-rotated corners of its bumper plus {@code
   * frontExtensionMeters} remain strictly inside the field perimeter walls.
   */
  public Translation2d clampInsideWalls(
      Translation2d position, double headingRad, double frontExtensionMeters) {
    Objects.requireNonNull(position, "position must not be null");
    double cos = Math.cos(headingRad);
    double sin = Math.sin(headingRad);
    double halfX = 0.5 * bumperLengthMeters;
    double halfY = 0.5 * bumperWidthMeters;
    double frontX = halfX + Math.max(0.0, frontExtensionMeters);
    double rearX = -halfX;

    double[][] corners = {
      {frontX, halfY},
      {frontX, -halfY},
      {rearX, halfY},
      {rearX, -halfY}
    };
    double minDx = Double.POSITIVE_INFINITY;
    double maxDx = Double.NEGATIVE_INFINITY;
    double minDy = Double.POSITIVE_INFINITY;
    double maxDy = Double.NEGATIVE_INFINITY;
    for (double[] pt : corners) {
      double wx = pt[0] * cos - pt[1] * sin;
      double wy = pt[0] * sin + pt[1] * cos;
      minDx = Math.min(minDx, wx);
      maxDx = Math.max(maxDx, wx);
      minDy = Math.min(minDy, wy);
      maxDy = Math.max(maxDy, wy);
    }
    double cx =
        Math.max(
            fieldOrigin.minWall(fieldLengthMeters) - minDx + wallPaddingMeters,
            Math.min(fieldOrigin.maxWall(fieldLengthMeters) - maxDx - wallPaddingMeters, position.getX()));
    double cy =
        Math.max(
            fieldOrigin.minWall(fieldWidthMeters) - minDy + wallPaddingMeters,
            Math.min(fieldOrigin.maxWall(fieldWidthMeters) - maxDy - wallPaddingMeters, position.getY()));
    return new Translation2d(cx, cy);
  }

  /**
   * Runs iterative pairwise rigid-body separation with subtle tangential sliding across all robots
   * in {@code xs} / {@code ys}, ensuring minimum center-to-center spacing {@link
   * #minRobotSpacingMeters()}.
   */
  public void resolveMultiRobotSpacing(double[] xs, double[] ys, int iterations) {
    Objects.requireNonNull(xs, "xs must not be null");
    Objects.requireNonNull(ys, "ys must not be null");
    int n = Math.min(xs.length, ys.length);
    double radius = 0.5 * Math.max(bumperLengthMeters, bumperWidthMeters);
    double minX = fieldOrigin.minWall(fieldLengthMeters) + radius;
    double maxX = fieldOrigin.maxWall(fieldLengthMeters) - radius;
    double minY = fieldOrigin.minWall(fieldWidthMeters) + radius;
    double maxY = fieldOrigin.maxWall(fieldWidthMeters) - radius;
    for (int iter = 0; iter < Math.max(1, iterations); iter++) {
      for (int i = 0; i < n; i++) {
        for (int j = i + 1; j < n; j++) {
          double dx = xs[j] - xs[i];
          double dy = ys[j] - ys[i];
          double dist = Math.hypot(dx, dy);
          if (dist < minRobotSpacingMeters) {
            double nx = dist > 1e-6 ? dx / dist : 1.0;
            double ny = dist > 1e-6 ? dy / dist : 0.0;
            double halfPush = 0.5 * ((minRobotSpacingMeters - dist) + 0.004);
            double tx = -ny * 0.012;
            double ty = nx * 0.012;
            xs[i] -= nx * halfPush - tx;
            ys[i] -= ny * halfPush - ty;
            xs[j] += nx * halfPush + tx;
            ys[j] += ny * halfPush + ty;
          }
        }
      }
      for (int i = 0; i < n; i++) {
        xs[i] = Math.max(minX, Math.min(maxX, xs[i]));
        ys[i] = Math.max(minY, Math.min(maxY, ys[i]));
      }
    }
  }

  public static final class Builder {
    private double bumperLengthMeters = DEFAULT_BUMPER_LENGTH_METERS;
    private double bumperWidthMeters = DEFAULT_BUMPER_WIDTH_METERS;
    private double wallPaddingMeters = DEFAULT_WALL_PADDING_METERS;
    private double minRobotSpacingMeters = DEFAULT_MIN_ROBOT_SPACING_METERS;
    private double fieldLengthMeters = DEFAULT_FIELD_LENGTH_METERS;
    private double fieldWidthMeters = DEFAULT_FIELD_WIDTH_METERS;
    private FieldOrigin fieldOrigin = FieldOrigin.CENTER_RED;

    private Builder() {}

    public Builder bumperLengthMeters(double v) {
      this.bumperLengthMeters = v;
      return this;
    }

    public Builder bumperWidthMeters(double v) {
      this.bumperWidthMeters = v;
      return this;
    }

    public Builder wallPaddingMeters(double v) {
      this.wallPaddingMeters = v;
      return this;
    }

    public Builder minRobotSpacingMeters(double v) {
      this.minRobotSpacingMeters = v;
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

    public RobotBoundaryConfig build() {
      return new RobotBoundaryConfig(
          bumperLengthMeters,
          bumperWidthMeters,
          wallPaddingMeters,
          minRobotSpacingMeters,
          fieldLengthMeters,
          fieldWidthMeters,
          fieldOrigin);
    }
  }
}
