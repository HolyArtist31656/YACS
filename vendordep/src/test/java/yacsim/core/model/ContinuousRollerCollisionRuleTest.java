// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.model;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import yacsim.core.physics.BoundingBox3d;

class ContinuousRollerCollisionRuleTest {
  /** All parts overlap at the origin, so every unpruned non parent-child pair collides. */
  private static final String MANIFEST =
      """
      {
        "schemaVersion": "1.0",
        "robotName": "RollerRuleBot",
        "chassis": {"name": "Chassis", "meshFile": "chassis.glb"},
        "links": [
          {"name": "IntakeArm", "meshFile": "arm.glb"},
          {"name": "Wrist", "meshFile": "wrist.glb"},
          {"name": "IntakeRoller", "meshFile": "intake.glb"},
          {"name": "Flywheel", "meshFile": "flywheel.glb"},
          {"name": "Turret", "meshFile": "turret.glb"}
        ],
        "joints": [
          {"name": "IntakeArm", "type": "revolute", "parentLink": "Chassis",
           "childLink": "IntakeArm", "axis": "Y"},
          {"name": "Wrist", "type": "revolute", "parentLink": "IntakeArm",
           "childLink": "Wrist", "axis": "Y"},
          {"name": "IntakeRoller", "type": "continuous", "parentLink": "IntakeArm",
           "childLink": "IntakeRoller", "axis": "Y", "wheelRadiusMeters": 0.03},
          {"name": "Flywheel", "type": "continuous", "parentLink": "Chassis",
           "childLink": "Flywheel", "axis": "Y", "wheelRadiusMeters": 0.05},
          {"name": "Turret", "type": "continuous", "parentLink": "Chassis",
           "childLink": "Turret", "axis": "Z"}
        ]
      }
      """;

  private static final List<String> MESHES =
      List.of("arm.glb", "wrist.glb", "intake.glb", "flywheel.glb", "turret.glb");

  @TempDir Path dir;
  private Path manifestFile;

  @BeforeEach
  void writeRobot() throws IOException {
    Files.write(dir.resolve("chassis.glb"), boxGlb(0.4));
    for (String mesh : MESHES) {
      Files.write(dir.resolve(mesh), boxGlb(0.1));
    }
    manifestFile = dir.resolve("yacsim-robot.json");
    Files.writeString(manifestFile, MANIFEST, StandardCharsets.UTF_8);
  }

  @Test
  void classifiesOnlyContinuousJointsWithRadiusAsRollers() throws IOException {
    CadRobotConfig config = CadRobotConfig.fromManifest(manifestFile);

    assertEquals(Set.of("IntakeRoller", "Flywheel"), RollerCollisionPolicy.apply(config));
  }

  @Test
  void prunesRollerPairsAndKeepsStructuralCollisions() throws IOException {
    CadRobotConfig config = CadRobotConfig.fromManifest(manifestFile);
    try (CadRobotSimulator sim = new CadRobotSimulator(config, false)) {
      sim.simIterate();
      assertTrue(sim.hasCollisionBetween("IntakeRoller", "Chassis"));
      assertTrue(sim.hasCollisionBetween("IntakeRoller", "Flywheel"));
    }

    RollerCollisionPolicy.apply(config);

    try (CadRobotSimulator sim = new CadRobotSimulator(config, false)) {
      sim.simIterate();
      assertFalse(
          sim.getLatestCollisions().stream()
              .anyMatch(e -> e.involves("IntakeRoller") || e.involves("Flywheel")));
      assertTrue(sim.hasCollisionBetween("Wrist", "Chassis"));
      assertTrue(sim.hasCollisionBetween("IntakeArm", "Turret"));
      assertTrue(sim.hasCollisionBetween("Wrist", "Turret"));
    }
  }

  @Test
  void prunedRollerStaysPrunedAfterPoseRebind() throws IOException {
    CadRobotConfig config = CadRobotConfig.fromManifest(manifestFile);
    RollerCollisionPolicy.apply(config);
    config.withComponentPoseSupplier(
        "IntakeRoller", () -> new Pose3d(0.0, 0.0, 0.0, new Rotation3d(0.0, 2.0, 0.0)));

    try (CadRobotSimulator sim = new CadRobotSimulator(config, false)) {
      sim.simIterate();
      assertFalse(sim.hasCollisionBetween("IntakeRoller", "Chassis"));
    }
  }

  @Test
  void keepsExtensionEnvelopeCheckForRollers() throws IOException {
    AtomicReference<Pose3d> rollerPose = new AtomicReference<>(new Pose3d());
    CadRobotConfig config =
        CadRobotConfig.fromManifest(manifestFile)
            .withExtensionEnvelope(new BoundingBox3d(-1.0, -1.0, -1.0, 1.0, 1.0, 1.0))
            .withComponentPoseSupplier("IntakeRoller", rollerPose::get);
    RollerCollisionPolicy.apply(config);

    try (CadRobotSimulator sim = new CadRobotSimulator(config, false)) {
      sim.simIterate();
      assertFalse(sim.hasExtensionViolation());

      rollerPose.set(new Pose3d(2.0, 0.0, 0.0, new Rotation3d()));
      sim.simIterate();
      assertTrue(sim.hasCollisionBetween("IntakeRoller", "ExtensionEnvelope"));
    }
  }

  @Test
  void preservesVisualGlbGeometryAndExportOrder() throws IOException {
    Path export = dir.resolve("export");
    CadRobotConfig config =
        CadRobotConfig.fromManifest(manifestFile).withAdvantageScopeExportDir(export);
    List<CadComponentConfig> before = List.copyOf(config.getComponents());

    RollerCollisionPolicy.apply(config);

    assertEquals(before, config.getComponents());
    assertTrue(config.getComponents().stream().allMatch(CadComponentConfig::isCollisionEnabled));
    try (CadRobotSimulator sim = new CadRobotSimulator(config, false)) {
      for (int i = 0; i < MESHES.size(); i++) {
        assertArrayEquals(
            Files.readAllBytes(dir.resolve(MESHES.get(i))),
            Files.readAllBytes(export.resolve("Robot_RollerRuleBot/model_" + i + ".glb")));
      }
    }
  }

  @Test
  void rejectsConfigWithoutManifest() {
    assertThrows(
        IllegalArgumentException.class,
        () -> RollerCollisionPolicy.apply(new CadRobotConfig("CodeOnlyBot")));
  }

  /** Minimal GLB holding a cube centered on the origin with the given half extent in meters. */
  private static byte[] boxGlb(double half) {
    String json =
        """
        {
          "asset": {"version": "2.0"},
          "accessors": [
            {"count": 36, "type": "SCALAR", "componentType": 5123},
            {"count": 8, "type": "VEC3", "componentType": 5126,
             "min": [-%1$s, -%1$s, -%1$s], "max": [%1$s, %1$s, %1$s]}
          ],
          "meshes": [{"primitives": [{"attributes": {"POSITION": 1}, "indices": 0}]}]
        }
        """
            .formatted(Double.toString(half));
    byte[] raw = json.getBytes(StandardCharsets.UTF_8);
    int length = (raw.length + 3) / 4 * 4;
    ByteBuffer glb = ByteBuffer.allocate(20 + length).order(ByteOrder.LITTLE_ENDIAN);
    glb.putInt(0x46546C67).putInt(2).putInt(20 + length).putInt(length).putInt(0x4E4F534A);
    glb.put(raw);
    while (glb.hasRemaining()) {
      glb.put((byte) ' ');
    }
    return glb.array();
  }
}
