// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.ballistics;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

class TrajectoryArcDeltaFilterTest {
  private static final double EPSILON = 0.125;

  private static Pose3d pose(double x, double y, double z) {
    return new Pose3d(x, y, z, new Rotation3d());
  }

  /** Straight line along X with one vertex per meter. */
  private static List<Pose3d> line(int vertices) {
    List<Pose3d> line = new ArrayList<>();
    for (int i = 0; i < vertices; i++) {
      line.add(pose(i, 0.0, 1.0));
    }
    return line;
  }

  private static List<Pose3d> lineWith(int vertices, int index, Pose3d replacement) {
    List<Pose3d> line = line(vertices);
    line.set(index, replacement);
    return line;
  }

  private static double[] xs(Pose3d[] poses) {
    return Arrays.stream(poses).mapToDouble(Pose3d::getX).toArray();
  }

  @Test
  void firstFrameIsAcceptedAndIdenticalFrameIsSuppressed() {
    var filter = new TrajectoryArcDeltaFilter(EPSILON, 10);

    assertArrayEquals(line(5).toArray(), filter.filter(line(5)).orElseThrow());
    assertTrue(filter.filter(line(5)).isEmpty());
    assertEquals(1, filter.getAcceptedFrames());
    assertEquals(1, filter.getSuppressedFrames());
    assertEquals(0, filter.getRejectedFrames());
  }

  @ParameterizedTest
  @ValueSource(ints = {0, 2, 4})
  void startMidpointAndEndEachTriggerOnlyAtEpsilon(int index) {
    var filter = new TrajectoryArcDeltaFilter(EPSILON, 10);
    filter.filter(line(5));

    assertTrue(filter.filter(lineWith(5, index, pose(index, 0.124, 1.0))).isEmpty());
    assertTrue(filter.filter(lineWith(5, index, pose(index, 0.125, 1.0))).isPresent());
  }

  @Test
  void displacementIsEuclideanAcrossAllThreeAxes() {
    var filter = new TrajectoryArcDeltaFilter(EPSILON, 10);
    filter.filter(line(5));

    // Each axis moves 0.08 m, which is below epsilon, but the 3D distance is 0.139 m.
    assertTrue(filter.filter(lineWith(5, 4, pose(4.08, 0.08, 1.08))).isPresent());
  }

  @Test
  void evenVertexCountUsesInterpolatedMidpoint() {
    var filter = new TrajectoryArcDeltaFilter(EPSILON, 10);
    filter.filter(line(4));

    // One of the two middle vertices moves by d, so the midpoint moves by d / 2.
    assertTrue(filter.filter(lineWith(4, 1, pose(1.0, 0.2, 1.0))).isEmpty());
    assertTrue(filter.filter(lineWith(4, 2, pose(2.0, 0.26, 1.0))).isPresent());
  }

  @Test
  void slowDriftPublishesOnceItAddsUpToEpsilon() {
    var filter = new TrajectoryArcDeltaFilter(EPSILON, 10);
    filter.filter(line(5));

    assertTrue(filter.filter(lineWith(5, 4, pose(4.0, 0.05, 1.0))).isEmpty());
    assertTrue(filter.filter(lineWith(5, 4, pose(4.0, 0.10, 1.0))).isEmpty());
    assertTrue(filter.filter(lineWith(5, 4, pose(4.0, 0.15, 1.0))).isPresent());
    assertTrue(filter.filter(lineWith(5, 4, pose(4.0, 0.20, 1.0))).isEmpty());
  }

  @Test
  void zeroEpsilonTurnsSuppressionOff() {
    var filter = new TrajectoryArcDeltaFilter(0.0, 10);

    assertTrue(filter.filter(line(3)).isPresent());
    assertTrue(filter.filter(line(3)).isPresent());
  }

  @Test
  void decimationUsesUniformStrideAndKeepsTheLastVertex() {
    assertArrayEquals(
        new double[] {0, 3, 6, 9},
        xs(new TrajectoryArcDeltaFilter(EPSILON, 4).filter(line(10)).orElseThrow()));
    // 10 segments into at most 3 gives stride 4, with a shorter final segment.
    assertArrayEquals(
        new double[] {0, 4, 8, 10},
        xs(new TrajectoryArcDeltaFilter(EPSILON, 4).filter(line(11)).orElseThrow()));
    assertArrayEquals(
        new double[] {0, 9},
        xs(new TrajectoryArcDeltaFilter(EPSILON, 2).filter(line(10)).orElseThrow()));
  }

  @Test
  void decimationNeverExceedsLimitAndAlwaysKeepsBothEnds() {
    for (int max = 2; max <= 20; max++) {
      for (int n = 1; n <= 100; n++) {
        List<Pose3d> input = line(n);
        Pose3d[] out = new TrajectoryArcDeltaFilter(EPSILON, max).filter(input).orElseThrow();
        String label = "n=" + n + ", max=" + max;

        assertTrue(out.length <= max, label);
        assertSame(input.get(0), out[0], label);
        assertSame(input.get(n - 1), out[out.length - 1], label);
        if (n <= max) {
          assertEquals(n, out.length, label);
        }
        for (int i = 2; i < out.length - 1; i++) {
          assertEquals(out[1].getX() - out[0].getX(), out[i].getX() - out[i - 1].getX(), label);
        }
      }
    }
  }

  @ParameterizedTest
  @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
  void nonFiniteCoordinateOnAnyAxisIsRejected(double bad) {
    // Vertex 1 is neither a compared point nor kept by decimation, but still rejects the frame.
    var filter = new TrajectoryArcDeltaFilter(EPSILON, 2);

    assertTrue(filter.filter(lineWith(5, 1, pose(bad, 0.0, 1.0))).isEmpty());
    assertTrue(filter.filter(lineWith(5, 1, pose(1.0, bad, 1.0))).isEmpty());
    assertTrue(filter.filter(lineWith(5, 1, pose(1.0, 0.0, bad))).isEmpty());
    assertEquals(3, filter.getRejectedFrames());
    assertEquals(0, filter.getAcceptedFrames());
    assertTrue(filter.filter(line(5)).isPresent());
  }

  @Test
  void rejectedFrameKeepsTheComparisonBaseline() {
    var filter = new TrajectoryArcDeltaFilter(EPSILON, 10);
    filter.filter(line(5));

    assertTrue(filter.filter(lineWith(5, 4, pose(Double.NaN, 0.0, 1.0))).isEmpty());
    assertTrue(filter.filter(lineWith(5, 2, null)).isEmpty());
    assertTrue(filter.filter(line(5)).isEmpty());
    assertEquals(2, filter.getRejectedFrames());
    assertEquals(1, filter.getSuppressedFrames());
  }

  @Test
  void emptyPolylineClearsOnceAndNextArcPublishes() {
    var filter = new TrajectoryArcDeltaFilter(EPSILON, 10);
    filter.filter(line(5));

    assertEquals(0, filter.filter(List.of()).orElseThrow().length);
    assertTrue(filter.filter(null).isEmpty());
    assertTrue(filter.filter(line(5)).isPresent());
  }

  @Test
  void resetAcceptsTheSameFrameAgain() {
    var filter = new TrajectoryArcDeltaFilter(EPSILON, 10);
    filter.filter(line(5));
    assertFalse(filter.filter(line(5)).isPresent());

    filter.reset();

    assertTrue(filter.filter(line(5)).isPresent());
    assertEquals(2, filter.getAcceptedFrames());
  }

  @Test
  void invalidSettingsAreRejected() {
    for (double epsilon : new double[] {-0.01, Double.NaN, Double.POSITIVE_INFINITY}) {
      assertThrows(IllegalArgumentException.class, () -> new TrajectoryArcDeltaFilter(epsilon, 10));
    }
    assertThrows(IllegalArgumentException.class, () -> new TrajectoryArcDeltaFilter(EPSILON, 1));
  }
}
