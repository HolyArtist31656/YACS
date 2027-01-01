// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.ballistics;

import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose3d;

/**
 * Decides whether a 3D trajectory polyline is worth publishing again, and limits its vertex count.
 *
 * <p>Each frame is compared with the last <em>accepted</em> frame, so slow drift still publishes
 * once it adds up to the epsilon. Only the first vertex, the last vertex and the midpoint are
 * compared. A change that leaves all three in place (for example, an S-bend around the midpoint, or
 * a pure rotation) is treated as redundant.
 *
 * <p>This class does no I/O and is not thread-safe. Use one instance per telemetry topic.
 */
public final class TrajectoryArcDeltaFilter {
  /** Start, midpoint and end, each as x, y, z. */
  private static final int KEY_COORDINATES = 9;

  private final double epsilonMeters;
  private final int maxVertices;

  private double[] lastKeyPoints = new double[KEY_COORDINATES];
  private double[] scratchKeyPoints = new double[KEY_COORDINATES];
  private boolean hasLastFrame = false;
  private boolean lastFrameEmpty = false;

  private int acceptedFrames = 0;
  private int suppressedFrames = 0;
  private int rejectedFrames = 0;

  /**
   * Creates a filter that accepts its first valid frame.
   *
   * @param epsilonMeters Smallest start, midpoint or end displacement that publishes again, in
   *     meters. Zero turns suppression off for non-empty polylines.
   * @param maxVertices Largest number of vertices in an accepted polyline, at least 2.
   * @throws IllegalArgumentException if {@code epsilonMeters} is negative or not finite, or {@code
   *     maxVertices} is less than 2.
   */
  public TrajectoryArcDeltaFilter(double epsilonMeters, int maxVertices) {
    if (!Double.isFinite(epsilonMeters) || epsilonMeters < 0.0) {
      throw new IllegalArgumentException(
          "epsilonMeters must be finite and >= 0, got " + epsilonMeters);
    }
    if (maxVertices < 2) {
      throw new IllegalArgumentException("maxVertices must be >= 2, got " + maxVertices);
    }
    this.epsilonMeters = epsilonMeters;
    this.maxVertices = maxVertices;
  }

  /**
   * Filters one polyline frame.
   *
   * <p>A frame with a null vertex or a NaN or infinite coordinate is rejected whole and does not
   * change the comparison baseline. An empty or null polyline is accepted once, so the caller can
   * clear a stale arc, and is then suppressed until a non-empty frame is accepted.
   *
   * @param polyline Ordered vertices along the trajectory, in field coordinates.
   * @return The vertices to publish, or {@link Optional#empty()} if nothing should be published. A
   *     present but zero-length array means that the displayed arc should be cleared.
   */
  public Optional<Pose3d[]> filter(List<Pose3d> polyline) {
    boolean empty = polyline == null || polyline.isEmpty();
    if (!empty) {
      if (!allVerticesFinite(polyline)) {
        rejectedFrames++;
        return Optional.empty();
      }
      computeKeyPoints(polyline, scratchKeyPoints);
    }

    if (hasLastFrame && empty == lastFrameEmpty && (empty || !movedAtLeastEpsilon())) {
      suppressedFrames++;
      return Optional.empty();
    }

    if (!empty) {
      double[] previous = lastKeyPoints;
      lastKeyPoints = scratchKeyPoints;
      scratchKeyPoints = previous;
    }
    hasLastFrame = true;
    lastFrameEmpty = empty;
    acceptedFrames++;
    return Optional.of(empty ? new Pose3d[0] : decimate(polyline));
  }

  /** Forgets the last accepted frame, so the next valid frame is accepted. Keeps the counters. */
  public void reset() {
    hasLastFrame = false;
  }

  /** @return Number of frames returned for publishing since construction. */
  public int getAcceptedFrames() {
    return acceptedFrames;
  }

  /** @return Number of valid but redundant frames since construction. */
  public int getSuppressedFrames() {
    return suppressedFrames;
  }

  /** @return Number of frames with a null vertex or non-finite coordinate since construction. */
  public int getRejectedFrames() {
    return rejectedFrames;
  }

  private static boolean allVerticesFinite(List<Pose3d> polyline) {
    for (Pose3d pose : polyline) {
      if (pose == null
          || !Double.isFinite(pose.getX())
          || !Double.isFinite(pose.getY())
          || !Double.isFinite(pose.getZ())) {
        return false;
      }
    }
    return true;
  }

  private static void computeKeyPoints(List<Pose3d> polyline, double[] out) {
    int last = polyline.size() - 1;
    writeMidpoint(polyline.get(0), polyline.get(0), out, 0);
    // With an even vertex count the midpoint lies halfway between the two middle vertices.
    writeMidpoint(polyline.get(last / 2), polyline.get(last - last / 2), out, 3);
    writeMidpoint(polyline.get(last), polyline.get(last), out, 6);
  }

  private static void writeMidpoint(Pose3d a, Pose3d b, double[] out, int offset) {
    out[offset] = 0.5 * a.getX() + 0.5 * b.getX();
    out[offset + 1] = 0.5 * a.getY() + 0.5 * b.getY();
    out[offset + 2] = 0.5 * a.getZ() + 0.5 * b.getZ();
  }

  private boolean movedAtLeastEpsilon() {
    for (int i = 0; i < KEY_COORDINATES; i += 3) {
      double dx = scratchKeyPoints[i] - lastKeyPoints[i];
      double dy = scratchKeyPoints[i + 1] - lastKeyPoints[i + 1];
      double dz = scratchKeyPoints[i + 2] - lastKeyPoints[i + 2];
      if (Math.sqrt(dx * dx + dy * dy + dz * dz) >= epsilonMeters) {
        return true;
      }
    }
    return false;
  }

  /** Keeps every stride-th vertex plus the last one. The final segment can be shorter. */
  private Pose3d[] decimate(List<Pose3d> polyline) {
    int segments = polyline.size() - 1;
    int stride = Math.max(1, Math.ceilDiv(segments, maxVertices - 1));
    int keptSegments = Math.ceilDiv(segments, stride);
    Pose3d[] kept = new Pose3d[keptSegments + 1];
    for (int i = 0; i < keptSegments; i++) {
      kept[i] = polyline.get(i * stride);
    }
    kept[keptSegments] = polyline.get(segments);
    return kept;
  }
}
