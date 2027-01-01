// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.cad;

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
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class StepWrapperHierarchyDetectorTest {
  private static final String WRAPPED =
      """
      {"nodes": [
        {"name": "Occurrence", "children": [1]},
        {"children": [2]},
        {"name": "SOLID", "children": [3]},
        {"name": "Part_1", "mesh": 0}
      ]}
      """;

  private static StepWrapperHierarchyDetector.Report inspect(String json) {
    return StepWrapperHierarchyDetector.inspectJson(json);
  }

  @Test
  void reportsDeepWrapperChainFromParentToChild() {
    var report = inspect(WRAPPED);

    assertEquals(
        List.of(List.of("Occurrence #0", "<unnamed #1>", "SOLID #2")), report.wrapperChains());
    assertTrue(report.duplicateGenericNames().isEmpty());
    assertTrue(report.emptyLeafNodes().isEmpty());
    assertTrue(report.hasPathologies());
    assertTrue(report.diagnostic().contains("deepest 3 nodes"));
    assertTrue(report.diagnostic().contains("directly from Onshape"));
  }

  @Test
  void findsChainWhenChildrenComeBeforeParents() {
    var report =
        inspect(
            """
            {"nodes": [
              {"mesh": 0, "name": "Arm"},
              {"children": [0]},
              {"children": [1]},
              {"children": [2]}
            ]}
            """);

    assertEquals(
        List.of(List.of("<unnamed #3>", "<unnamed #2>", "<unnamed #1>")), report.wrapperChains());
  }

  @Test
  void ignoresShallowNamedBranchingAndMeshNodes() {
    var report =
        inspect(
            """
            {"nodes": [
              {"name": "Robot", "children": [1]},
              {"name": "Occurrence", "children": [2]},
              {"name": "Occurrence 2", "children": [3]},
              {"name": "Arm", "children": [4]},
              {"name": "SOLID", "mesh": 0, "children": [5]},
              {"children": [6, 7]},
              {"name": "Left", "mesh": 0},
              {"name": "Right", "mesh": 0}
            ]}
            """);

    assertFalse(report.hasPathologies());
    assertEquals("", report.diagnostic());
  }

  @ParameterizedTest
  @ValueSource(
      strings = {"Occurrence", "occurrence_12", "SOLID", "Solid.001", "Part_1", "Part 1", "NAUO7"})
  void countsDuplicateGenericNames(String name) {
    String node = "{\"name\": \"" + name + "\", \"mesh\": 0}";

    var report = inspect("{\"nodes\": [" + node + "," + node + "]}");

    assertEquals(Map.of(name, 2), report.duplicateGenericNames());
    assertTrue(report.diagnostic().contains(name + " x2"));
  }

  @ParameterizedTest
  @ValueSource(strings = {"Wheel", "SolidRoller", "Partition", "Part_1_Bracket"})
  void doesNotTreatDescriptiveNamesAsGeneric(String name) {
    String node = "{\"name\": \"" + name + "\", \"mesh\": 0}";

    assertFalse(inspect("{\"nodes\": [" + node + "," + node + "]}").hasPathologies());
  }

  @Test
  void reportsEmptyLeavesButNotNodesWithContent() {
    var report =
        inspect(
            """
            {"nodes": [
              {"name": "Ghost"},
              {"children": []},
              {"camera": 0},
              {"skin": 0},
              {"extensions": {"KHR_lights_punctual": {"light": 0}}},
              {"mesh": 0}
            ]}
            """);

    assertEquals(List.of("Ghost #0", "<unnamed #1>"), report.emptyLeafNodes());
    assertTrue(report.diagnostic().contains("Empty leaf nodes: 2"));
  }

  @Test
  void handlesVeryDeepChainWithoutStackOverflow() {
    int depth = 20_000;
    StringBuilder json = new StringBuilder("{\"nodes\": [");
    for (int i = 0; i < depth; i++) {
      json.append("{\"children\": [").append(i + 1).append("]},");
    }
    json.append("{\"mesh\": 0}]}");

    assertEquals(depth, inspect(json.toString()).wrapperChains().get(0).size());
  }

  @Test
  void acceptsFileWithoutNodes() {
    assertFalse(inspect("{\"asset\": {\"version\": \"2.0\"}}").hasPathologies());
  }

  @Test
  void terminatesOnWrapperCycle() {
    var report = inspect("{\"nodes\": [{\"children\": [1]}, {\"children\": [0]}]}");

    assertTrue(report.wrapperChains().isEmpty());
  }

  @ParameterizedTest
  @ValueSource(
      strings = {
        "not json",
        "[]",
        "{\"nodes\": 5}",
        "{\"nodes\": [5]}",
        "{\"nodes\": [{\"children\": [9]}]}",
        "{\"nodes\": [{\"children\": [0.5]}]}",
        "{\"nodes\": [{\"children\": [2]}, {\"children\": [2]}, {}]}"
      })
  void rejectsMalformedInput(String json) {
    assertThrows(CadMeshValidationException.class, () -> inspect(json));
  }

  @Test
  void reportIsUnmodifiable() {
    var report = inspect(WRAPPED);

    assertThrows(UnsupportedOperationException.class, () -> report.wrapperChains().get(0).clear());
    assertThrows(
        UnsupportedOperationException.class, () -> report.duplicateGenericNames().put("x", 2));
  }

  @Test
  void inspectsGlbAndGltfFiles(@TempDir Path dir) throws IOException {
    Path gltf = Files.writeString(dir.resolve("model.gltf"), WRAPPED);
    Path glb = Files.write(dir.resolve("model.glb"), glb(WRAPPED));

    assertEquals(inspect(WRAPPED), StepWrapperHierarchyDetector.inspect(gltf));
    assertEquals(inspect(WRAPPED), StepWrapperHierarchyDetector.inspect(glb));
  }

  @Test
  void rejectsTruncatedGlbAndFormatsWithoutHierarchy(@TempDir Path dir) throws IOException {
    byte[] full = glb(WRAPPED);
    Path truncated = Files.write(dir.resolve("cut.glb"), java.util.Arrays.copyOf(full, 30));
    Path tiny = Files.write(dir.resolve("tiny.glb"), new byte[4]);
    Path stl = Files.writeString(dir.resolve("model.stl"), "solid x");

    for (Path path : List.of(truncated, tiny, stl)) {
      assertThrows(
          CadMeshValidationException.class, () -> StepWrapperHierarchyDetector.inspect(path));
    }
  }

  private static byte[] glb(String json) {
    byte[] chunk = json.getBytes(StandardCharsets.UTF_8);
    int padded = (chunk.length + 3) & ~3;
    ByteBuffer buffer = ByteBuffer.allocate(20 + padded).order(ByteOrder.LITTLE_ENDIAN);
    buffer.putInt(0x46546C67).putInt(2).putInt(20 + padded).putInt(padded).putInt(0x4E4F534A);
    buffer.put(chunk);
    while (buffer.hasRemaining()) {
      buffer.put((byte) ' ');
    }
    return buffer.array();
  }
}
