// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;

final class CadInertiaTriangleInequalityTest {

  @Test
  void acceptsPhysicallyRealizableChassisInertiaTensor() {
    assertDoesNotThrow(() -> CadPhysicalSpecExtractor.validatePrincipalMoments(3.2, 3.8, 5.6));
    assertDoesNotThrow(
        () -> CadPhysicalSpecExtractor.validateInertiaTensor(3.2, 3.8, 5.6, 0.12, -0.05, 0.08));
  }

  @Test
  void rejectsTriangleInequalityViolation() {
    assertThrows(
        IllegalArgumentException.class,
        () -> CadPhysicalSpecExtractor.validatePrincipalMoments(1.0, 1.0, 2.5));
    assertThrows(
        IllegalArgumentException.class,
        () -> CadPhysicalSpecExtractor.validatePrincipalMoments(5.0, 1.0, 1.0));
  }

  @Test
  void rejectsNonPositiveDefiniteOffDiagonalTensor() {
    assertThrows(
        IllegalArgumentException.class,
        () -> CadPhysicalSpecExtractor.validateInertiaTensor(2.0, 2.0, 3.0, 2.5, 0.0, 0.0));
  }
}
