// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.manifest;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Map;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.physics.CadMassProperties;
import yacsim.core.physics.CadPhysicalSpecExtractor;
import yacsim.core.util.MinimalJson;

/** Checks that Java reads the manifests that tools/onshape-exporter writes for nested mates. */
final class ExporterFieldParityTest {
  private static final String MASS_PROPERTIES =
      """
      {
        "volumeCubicMeters": 0.001, "massKilograms": 2.0, "centerOfMassMeters": [0.1, 0.0, 0.02],
        "ixxKgM2": 0.02, "iyyKgM2": 0.03, "izzKgM2": 0.04,
        "ixyKgM2": -0.004, "ixzKgM2": 0.002, "iyzKgM2": -0.001
      }
      """;

  private static final String MANIFEST =
      """
      {
        "schemaVersion": "1.0",
        "robotName": "NestedBot",
        "chassis": {"name": "Chassis", "meshFile": "model.glb"},
        "links": [
          {"name": "Turret", "meshFile": "model_0.glb", "massProperties": %1$s},
          {"name": "Hood", "meshFile": "model_1.glb", "massProperties": %1$s}
        ],
        "joints": [
          {"name": "Turret", "type": "revolute", "parentLink": "Chassis", "childLink": "Turret",
           "originMeters": [0.1, 0.0, 0.4], "axis": "Z", "minLimit": -1.0, "maxLimit": 1.0},
          {"name": "Hood", "type": "revolute", "parentLink": "Turret", "childLink": "Hood",
           "originMeters": [0.1, 0.0, 0.1], "axis": "Z", "minLimit": -1.0, "maxLimit": 1.0}
        ]
      }
      """
          .formatted(MASS_PROPERTIES);

  @Test
  void loadsNestedJointsAndMassFromAnExportedManifest() {
    CadRobotManifest manifest = CadManifestLoader.parseJson(MANIFEST);

    CadJointManifest hood = manifest.joints().get(1);
    assertEquals("Turret", hood.parentLink());
    assertEquals(new Translation3d(0.1, 0.0, 0.1), hood.originMeters());
    CadMassProperties mass = manifest.links().get(1).massProperties().orElseThrow();
    assertEquals(
        new CadMassProperties(0.001, 2.0, new Translation3d(0.1, 0.0, 0.02), 0.02, 0.03, 0.04),
        mass);
  }

  @Test
  void exportedTensorKeysPassTheJavaInertiaCheck() {
    Map<?, ?> tensor = (Map<?, ?>) MinimalJson.parse(MASS_PROPERTIES);
    assertDoesNotThrow(
        () ->
            CadPhysicalSpecExtractor.validateInertiaTensor(
                number(tensor, "ixxKgM2"),
                number(tensor, "iyyKgM2"),
                number(tensor, "izzKgM2"),
                number(tensor, "ixyKgM2"),
                number(tensor, "ixzKgM2"),
                number(tensor, "iyzKgM2")));
  }

  private static double number(Map<?, ?> values, String key) {
    return ((Number) values.get(key)).doubleValue();
  }
}
