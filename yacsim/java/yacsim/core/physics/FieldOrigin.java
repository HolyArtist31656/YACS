// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Where field coordinates start, and which way X and Y point. Z always points up.
 *
 * <p>All field poses that meet in one simulation have to use the same origin: robots, game pieces,
 * walls, obstacles and shots. The default everywhere is {@link #CENTER_RED}.
 *
 * <p>The two origins are turned by 180 degrees. For a field of length {@code L} and width {@code
 * W}, a pose {@code (x, y, heading)} becomes {@code (L/2 - x, W/2 - y, heading + 180 deg)} in both
 * directions. Field-relative velocities and spins change the sign of X and Y.
 */
public enum FieldOrigin {
  /**
   * The center of the field with X toward the blue wall: WPILib 2027 and AdvantageScope Center/Red.
   * The walls are at plus and minus half of the field size.
   */
  CENTER_RED,

  /**
   * The right-hand corner of the blue alliance wall with X toward the red wall, as in WPILib up to
   * 2026. The walls are at zero and at the full field size.
   */
  BLUE;

  /** Root-level key that names the origin of a {@code yacsim-field.json} file. */
  public static final String JSON_KEY = "fieldOrigin";

  private static final Rotation2d HALF_TURN_2D = Rotation2d.fromRadians(Math.PI);
  private static final Rotation3d HALF_TURN_3D = new Rotation3d(0.0, 0.0, Math.PI);

  /**
   * Returns the X or Y coordinate of the wall on the negative side.
   *
   * @param fieldSizeMeters field length for X, field width for Y
   * @return wall coordinate in meters
   */
  public double minWall(double fieldSizeMeters) {
    return this == BLUE ? 0.0 : -0.5 * fieldSizeMeters;
  }

  /**
   * Returns the X or Y coordinate of the wall on the positive side.
   *
   * @param fieldSizeMeters field length for X, field width for Y
   * @return wall coordinate in meters
   */
  public double maxWall(double fieldSizeMeters) {
    return this == BLUE ? fieldSizeMeters : 0.5 * fieldSizeMeters;
  }

  /** Converts a point from this origin to {@code target}. */
  public Translation2d convert(
      Translation2d point, FieldOrigin target, double fieldLengthMeters, double fieldWidthMeters) {
    Objects.requireNonNull(point, "point must not be null");
    return isSame(target)
        ? point
        : new Translation2d(
            0.5 * fieldLengthMeters - point.getX(), 0.5 * fieldWidthMeters - point.getY());
  }

  /** Converts a point from this origin to {@code target}. The height stays the same. */
  public Translation3d convert(
      Translation3d point, FieldOrigin target, double fieldLengthMeters, double fieldWidthMeters) {
    Objects.requireNonNull(point, "point must not be null");
    return isSame(target)
        ? point
        : new Translation3d(
            0.5 * fieldLengthMeters - point.getX(),
            0.5 * fieldWidthMeters - point.getY(),
            point.getZ());
  }

  /** Converts a 2D pose from this origin to {@code target}. */
  public Pose2d convert(
      Pose2d pose, FieldOrigin target, double fieldLengthMeters, double fieldWidthMeters) {
    Objects.requireNonNull(pose, "pose must not be null");
    return isSame(target)
        ? pose
        : new Pose2d(
            convert(pose.getTranslation(), target, fieldLengthMeters, fieldWidthMeters),
            pose.getRotation().plus(HALF_TURN_2D));
  }

  /** Converts a 3D pose from this origin to {@code target}. The height stays the same. */
  public Pose3d convert(
      Pose3d pose, FieldOrigin target, double fieldLengthMeters, double fieldWidthMeters) {
    Objects.requireNonNull(pose, "pose must not be null");
    return isSame(target)
        ? pose
        : new Pose3d(
            convert(pose.getTranslation(), target, fieldLengthMeters, fieldWidthMeters),
            pose.getRotation().rotateBy(HALF_TURN_3D));
  }

  /** Converts a box in field coordinates from this origin to {@code target}. */
  public BoundingBox3d convert(
      BoundingBox3d box, FieldOrigin target, double fieldLengthMeters, double fieldWidthMeters) {
    Objects.requireNonNull(box, "box must not be null");
    double middleX = 0.5 * fieldLengthMeters;
    double middleY = 0.5 * fieldWidthMeters;
    return isSame(target)
        ? box
        : new BoundingBox3d(
            middleX - box.maxX(),
            middleY - box.maxY(),
            box.minZ(),
            middleX - box.minX(),
            middleY - box.minY(),
            box.maxZ());
  }

  /** Converts a field-relative velocity or spin, which has a direction but no place. */
  public Translation3d convertDirection(Translation3d vector, FieldOrigin target) {
    Objects.requireNonNull(vector, "vector must not be null");
    return isSame(target)
        ? vector
        : new Translation3d(-vector.getX(), -vector.getY(), vector.getZ());
  }

  private boolean isSame(FieldOrigin target) {
    return this == Objects.requireNonNull(target, "target must not be null");
  }
}
