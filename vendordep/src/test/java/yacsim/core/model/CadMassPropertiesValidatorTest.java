// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.model;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Nested;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.physics.BoundingBox3d;
import yacsim.core.physics.CadMassProperties;

final class CadMassPropertiesValidatorTest {

  private static final BoundingBox3d UNIT_BOX = new BoundingBox3d(-0.5, -0.5, 0.0, 0.5, 0.5, 1.0);

  @Nested
  final class Mass {

    @ParameterizedTest
    @ValueSource(doubles = {Double.MIN_VALUE, 1e-6, 0.25, 54.4, 1e6})
    void acceptsPositiveFiniteMass(double massKg) {
      assertEquals(massKg, CadMassPropertiesValidator.requirePositiveFiniteMass(massKg));
    }

    @ParameterizedTest
    @ValueSource(
        doubles = {
          0.0,
          -0.0,
          -1e-9,
          -3.0,
          Double.NaN,
          Double.POSITIVE_INFINITY,
          Double.NEGATIVE_INFINITY
        })
    void rejectsNonPositiveOrNonFiniteMass(double massKg) {
      IllegalArgumentException e =
          assertThrows(
              IllegalArgumentException.class,
              () -> CadMassPropertiesValidator.requirePositiveFiniteMass(massKg));
      assertTrue(e.getMessage().contains("Mass"), e.getMessage());
    }
  }

  @Nested
  final class CenterOfMass {

    @Test
    void acceptsCenterOfMassInsideBounds() {
      Translation3d com = new Translation3d(0.1, -0.2, 0.3);
      assertSame(com, CadMassPropertiesValidator.requireCenterOfMassWithin(com, UNIT_BOX));
    }

    @Test
    void acceptsCenterOfMassOnEveryBoundaryCorner() {
      assertDoesNotThrow(
          () ->
              CadMassPropertiesValidator.requireCenterOfMassWithin(
                  new Translation3d(-0.5, -0.5, 0.0), UNIT_BOX));
      assertDoesNotThrow(
          () ->
              CadMassPropertiesValidator.requireCenterOfMassWithin(
                  new Translation3d(0.5, 0.5, 1.0), UNIT_BOX));
    }

    @Test
    void acceptsCenterOfMassWithinToleranceOfBoundary() {
      double nudge = 0.5 * CadMassPropertiesValidator.COM_BOUNDS_TOLERANCE_METERS;
      assertDoesNotThrow(
          () ->
              CadMassPropertiesValidator.requireCenterOfMassWithin(
                  new Translation3d(0.5 + nudge, 0.0, -nudge), UNIT_BOX));
    }

    @ParameterizedTest
    @CsvSource({
      "0.51, 0.0, 0.5, x",
      "-0.51, 0.0, 0.5, x",
      "0.0, 0.51, 0.5, y",
      "0.0, -0.51, 0.5, y",
      "0.0, 0.0, 1.01, z",
      "0.0, 0.0, -0.01, z"
    })
    void rejectsCenterOfMassOutsideEachFace(double x, double y, double z, String axis) {
      IllegalArgumentException e =
          assertThrows(
              IllegalArgumentException.class,
              () ->
                  CadMassPropertiesValidator.requireCenterOfMassWithin(
                      new Translation3d(x, y, z), UNIT_BOX));
      assertTrue(e.getMessage().contains(axis + "="), e.getMessage());
    }

    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void rejectsNonFiniteCenterOfMass(double bad) {
      assertThrows(
          IllegalArgumentException.class,
          () -> CadMassPropertiesValidator.requireFiniteCenterOfMass(new Translation3d(0, bad, 0)));
      // A non-finite coordinate must not slip through the bounds comparison.
      assertThrows(
          IllegalArgumentException.class,
          () ->
              CadMassPropertiesValidator.requireCenterOfMassWithin(
                  new Translation3d(0, 0, bad), UNIT_BOX));
    }

    @Test
    void rejectsNullArguments() {
      assertThrows(
          NullPointerException.class,
          () -> CadMassPropertiesValidator.requireCenterOfMassWithin(null, UNIT_BOX));
      assertThrows(
          NullPointerException.class,
          () ->
              CadMassPropertiesValidator.requireCenterOfMassWithin(
                  new Translation3d(0.0, 0.0, 0.5), null));
    }
  }

  @Nested
  final class PrincipalTriangleInequality {

    @Test
    void acceptsSolidBoxMoments() {
      CadMassProperties box =
          CadMassProperties.fromBoundingBox(new BoundingBox3d(0, 0, 0, 0.8, 0.6, 0.2), 2700.0);
      assertDoesNotThrow(
          () ->
              CadMassPropertiesValidator.requirePrincipalTriangleInequality(
                  box.ixxKgM2(), box.iyyKgM2(), box.izzKgM2()));
    }

    @Test
    void acceptsThinPlateEqualityCase() {
      // A flat plate in the XY plane has Izz == Ixx + Iyy exactly.
      assertDoesNotThrow(
          () -> CadMassPropertiesValidator.requirePrincipalTriangleInequality(1.0, 2.0, 3.0));
    }

    @Test
    void acceptsCadRoundingInsideRelativeTolerance() {
      double izz = 3.0 * (1.0 + 1e-12);
      assertDoesNotThrow(
          () -> CadMassPropertiesValidator.requirePrincipalTriangleInequality(1.0, 2.0, izz));
    }

    @Test
    void relativeToleranceScalesToSmallParts() {
      // A small gear: the same 0.1% violation must fail at 1e-6 kg*m^2 as at 1 kg*m^2.
      double s = 1e-6;
      assertThrows(
          IllegalArgumentException.class,
          () ->
              CadMassPropertiesValidator.requirePrincipalTriangleInequality(
                  1.0 * s, 2.0 * s, 3.003 * s));
    }

    @ParameterizedTest
    @CsvSource({
      "1.0, 1.0, 2.5, Ixx + Iyy >= Izz",
      "5.0, 1.0, 1.0, Iyy + Izz >= Ixx",
      "1.0, 4.0, 2.0, Izz + Ixx >= Iyy"
    })
    void rejectsEachTriangleViolation(double ixx, double iyy, double izz, String inequality) {
      IllegalArgumentException e =
          assertThrows(
              IllegalArgumentException.class,
              () -> CadMassPropertiesValidator.requirePrincipalTriangleInequality(ixx, iyy, izz));
      assertTrue(e.getMessage().contains(inequality), e.getMessage());
    }

    @ParameterizedTest
    @CsvSource({
      "0.0, 1.0, 1.0, Ixx",
      "1.0, -1.0, 1.0, Iyy",
      "1.0, 1.0, NaN, Izz",
      "Infinity, 1.0, 1.0, Ixx"
    })
    void rejectsNonPositiveOrNonFiniteMoments(
        double ixx, double iyy, double izz, String offendingMoment) {
      IllegalArgumentException e =
          assertThrows(
              IllegalArgumentException.class,
              () -> CadMassPropertiesValidator.requirePrincipalTriangleInequality(ixx, iyy, izz));
      assertTrue(e.getMessage().startsWith(offendingMoment), e.getMessage());
    }
  }

  @Nested
  final class SymmetricInertiaTensor {

    @Test
    void acceptsDiagonalTensorAndReturnsSortedPrincipalMoments() {
      double[] principal =
          CadMassPropertiesValidator.requireSymmetricInertiaTensor(
              new double[][] {{3.8, 0, 0}, {0, 3.2, 0}, {0, 0, 5.6}});
      assertArrayEquals(new double[] {3.2, 3.8, 5.6}, principal, 0.0);
    }

    @Test
    void recoversPrincipalMomentsOfRotatedBox() {
      double[] expected = {0.4, 0.9, 1.1};
      double[][] tensor = rotate(diagonal(0.9, 0.4, 1.1), 0.7, -0.35);
      // The rotation must actually produce products of inertia for this test to mean anything.
      assertTrue(Math.abs(tensor[0][1]) > 1e-3 && Math.abs(tensor[0][2]) > 1e-3);

      double[] principal = CadMassPropertiesValidator.requireSymmetricInertiaTensor(tensor);
      assertArrayEquals(expected, principal, 1e-12);
    }

    @Test
    void doesNotModifyInputTensor() {
      double[][] tensor = rotate(diagonal(1.0, 2.0, 2.5), 0.3, 0.2);
      double[][] copy = {tensor[0].clone(), tensor[1].clone(), tensor[2].clone()};
      CadMassPropertiesValidator.requireSymmetricInertiaTensor(tensor);
      for (int i = 0; i < 3; i++) {
        assertArrayEquals(copy[i], tensor[i], 0.0);
      }
    }

    @Test
    void acceptsAsymmetryWithinRelativeTolerance() {
      double[][] tensor = rotate(diagonal(1.0, 2.0, 2.5), 0.3, 0.2);
      tensor[1][0] += 1e-12;
      assertDoesNotThrow(() -> CadMassPropertiesValidator.requireSymmetricInertiaTensor(tensor));
    }

    @ParameterizedTest
    @CsvSource({"0, 1", "0, 2", "1, 2"})
    void rejectsAsymmetricTensor(int row, int col) {
      double[][] tensor = rotate(diagonal(1.0, 2.0, 2.5), 0.3, 0.2);
      tensor[row][col] += 0.05;
      IllegalArgumentException e =
          assertThrows(
              IllegalArgumentException.class,
              () -> CadMassPropertiesValidator.requireSymmetricInertiaTensor(tensor));
      assertTrue(e.getMessage().contains("symmetric"), e.getMessage());
      assertTrue(e.getMessage().contains("[" + row + "][" + col + "]"), e.getMessage());
    }

    @Test
    void rejectsNonPositiveDefiniteTensor() {
      // Diagonal is positive and passes the triangle inequality, but Ixy is too large.
      IllegalArgumentException e =
          assertThrows(
              IllegalArgumentException.class,
              () ->
                  CadMassPropertiesValidator.requireSymmetricInertiaTensor(
                      new double[][] {{2.0, 2.5, 0.0}, {2.5, 2.0, 0.0}, {0.0, 0.0, 3.0}}));
      assertTrue(e.getMessage().contains("positive-definite"), e.getMessage());
    }

    @Test
    void rejectsTensorWhosePrincipalMomentsFailTriangleInequality() {
      // Principal moments (0.1, 0.1, 2.8) rotated so that the largest axis is (1, 1, 1) / sqrt(3).
      // The diagonal is (1, 1, 1), which passes a naive diagonal-only triangle check.
      double[][] tensor = {{1.0, 0.9, 0.9}, {0.9, 1.0, 0.9}, {0.9, 0.9, 1.0}};
      assertDoesNotThrow(
          () -> CadMassPropertiesValidator.requirePrincipalTriangleInequality(1.0, 1.0, 1.0));

      IllegalArgumentException e =
          assertThrows(
              IllegalArgumentException.class,
              () -> CadMassPropertiesValidator.requireSymmetricInertiaTensor(tensor));
      assertTrue(e.getMessage().contains("triangle inequality"), e.getMessage());
    }

    @Test
    void rejectsNonPositiveDiagonal() {
      assertThrows(
          IllegalArgumentException.class,
          () ->
              CadMassPropertiesValidator.requireSymmetricInertiaTensor(
                  new double[][] {{1.0, 0, 0}, {0, 0.0, 0}, {0, 0, 1.0}}));
    }

    @Test
    void rejectsNonFiniteEntry() {
      double[][] tensor = diagonal(1.0, 1.0, 1.0);
      tensor[2][1] = Double.NaN;
      IllegalArgumentException e =
          assertThrows(
              IllegalArgumentException.class,
              () -> CadMassPropertiesValidator.requireSymmetricInertiaTensor(tensor));
      assertTrue(e.getMessage().contains("[2][1]"), e.getMessage());
    }

    @Test
    void rejectsWrongShapeAndNulls() {
      assertThrows(
          IllegalArgumentException.class,
          () ->
              CadMassPropertiesValidator.requireSymmetricInertiaTensor(
                  new double[][] {{1.0, 0}, {0, 1.0}}));
      assertThrows(
          IllegalArgumentException.class,
          () ->
              CadMassPropertiesValidator.requireSymmetricInertiaTensor(
                  new double[][] {{1.0, 0, 0}, {0, 1.0}, {0, 0, 1.0}}));
      assertThrows(
          NullPointerException.class,
          () -> CadMassPropertiesValidator.requireSymmetricInertiaTensor(null));
      assertThrows(
          NullPointerException.class,
          () ->
              CadMassPropertiesValidator.requireSymmetricInertiaTensor(
                  new double[][] {{1.0, 0, 0}, null, {0, 0, 1.0}}));
    }
  }

  @Nested
  final class WholeRecord {

    @Test
    void acceptsBoundingBoxEstimateInsideItsOwnBounds() {
      BoundingBox3d mesh = new BoundingBox3d(-0.4, -0.3, 0.0, 0.4, 0.3, 0.15);
      CadMassProperties props = CadMassProperties.fromBoundingBox(mesh, 1200.0);
      assertSame(props, CadMassPropertiesValidator.validate(props));
      assertSame(props, CadMassPropertiesValidator.validate(props, mesh));
    }

    @Test
    void rejectsZeroMassRecord() {
      CadMassProperties props =
          new CadMassProperties(1e-3, 0.0, new Translation3d(), 1.0, 1.0, 1.0);
      assertThrows(
          IllegalArgumentException.class, () -> CadMassPropertiesValidator.validate(props));
    }

    @Test
    void rejectsNullCenterOfMass() {
      CadMassProperties props = new CadMassProperties(1e-3, 2.0, null, 1.0, 1.0, 1.0);
      assertThrows(NullPointerException.class, () -> CadMassPropertiesValidator.validate(props));
    }

    @Test
    void rejectsTriangleViolationInRecord() {
      CadMassProperties props =
          new CadMassProperties(1e-3, 2.0, new Translation3d(), 0.1, 0.1, 1.0);
      assertThrows(
          IllegalArgumentException.class, () -> CadMassPropertiesValidator.validate(props));
    }

    @Test
    void rejectsCenterOfMassOutsideMeshBounds() {
      CadMassProperties props =
          new CadMassProperties(1e-3, 2.0, new Translation3d(0.0, 0.0, 1.5), 1.0, 1.0, 1.0);
      assertDoesNotThrow(() -> CadMassPropertiesValidator.validate(props));
      assertThrows(
          IllegalArgumentException.class,
          () -> CadMassPropertiesValidator.validate(props, UNIT_BOX));
    }

    @Test
    void rejectsNullRecord() {
      assertThrows(NullPointerException.class, () -> CadMassPropertiesValidator.validate(null));
    }
  }

  private static double[][] diagonal(double a, double b, double c) {
    return new double[][] {{a, 0, 0}, {0, b, 0}, {0, 0, c}};
  }

  /** Returns {@code R * tensor * R^T} with {@code R = Rz(yaw) * Rx(roll)}. */
  private static double[][] rotate(double[][] tensor, double yaw, double roll) {
    double cz = Math.cos(yaw);
    double sz = Math.sin(yaw);
    double cx = Math.cos(roll);
    double sx = Math.sin(roll);
    double[][] rz = {{cz, -sz, 0}, {sz, cz, 0}, {0, 0, 1}};
    double[][] rx = {{1, 0, 0}, {0, cx, -sx}, {0, sx, cx}};
    double[][] r = multiply(rz, rx);
    double[][] rt = new double[3][3];
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        rt[i][j] = r[j][i];
      }
    }
    return multiply(multiply(r, tensor), rt);
  }

  private static double[][] multiply(double[][] a, double[][] b) {
    double[][] out = new double[3][3];
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        for (int k = 0; k < 3; k++) {
          out[i][j] += a[i][k] * b[k][j];
        }
      }
    }
    return out;
  }
}
