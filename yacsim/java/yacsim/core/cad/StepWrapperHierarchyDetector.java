// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.cad;

import java.io.DataInputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.regex.Pattern;
import yacsim.core.util.MinimalJson;

/**
 * Detects node hierarchy problems that are typical of a {@code .glb}/{@code .gltf} file made by
 * way of a STEP file: deep chains of single-child wrapper nodes, repeated generic node names and
 * empty leaf nodes.
 *
 * <p>The checks are heuristics on node names and structure. They do not prove how a file was made,
 * and they never change or reject the file. Only the glTF JSON is read, never the binary chunk. Use
 * it at export or test time, not in a robot loop.
 */
public final class StepWrapperHierarchyDetector {
  /** Number of nested wrapper nodes at which a chain is reported. */
  public static final int MIN_WRAPPER_CHAIN_DEPTH = 3;

  private static final int GLB_MAGIC = 0x46546C67;
  private static final int GLB_JSON_CHUNK = 0x4E4F534A;
  private static final int GLB_HEADER_BYTES = 20;
  private static final int MAX_EXAMPLES = 3;

  /** Matches names such as {@code Occurrence}, {@code SOLID_2}, {@code Part_1} and {@code NAUO7}. */
  private static final Pattern GENERIC_NAME =
      Pattern.compile("(?:occurrence|solid|part|nauo)[ _.:\\-0-9]*", Pattern.CASE_INSENSITIVE);

  private StepWrapperHierarchyDetector() {}

  /**
   * The findings for one file. A node without a name is shown as {@code <unnamed #index>}, a named
   * node as {@code name #index}.
   *
   * @param wrapperChains Chains of at least {@link #MIN_WRAPPER_CHAIN_DEPTH} wrapper nodes, each
   *     listed from parent to child.
   * @param duplicateGenericNames Generic names used by two or more nodes, with the node count.
   * @param emptyLeafNodes Nodes without children, mesh, camera, skin or extensions.
   */
  public record Report(
      List<List<String>> wrapperChains,
      Map<String, Integer> duplicateGenericNames,
      List<String> emptyLeafNodes) {
    /** Compact constructor making unmodifiable copies that keep the node order. */
    public Report {
      wrapperChains = wrapperChains.stream().map(List::copyOf).toList();
      duplicateGenericNames =
          Collections.unmodifiableMap(new LinkedHashMap<>(duplicateGenericNames));
      emptyLeafNodes = List.copyOf(emptyLeafNodes);
    }

    /**
     * @return {@code true} if any problem was found.
     */
    public boolean hasPathologies() {
      return !wrapperChains.isEmpty()
          || !duplicateGenericNames.isEmpty()
          || !emptyLeafNodes.isEmpty();
    }

    /**
     * @return A multi-line message that lists the findings and what to do, or an empty string if
     *     there are none.
     */
    public String diagnostic() {
      if (!hasPathologies()) {
        return "";
      }
      StringBuilder sb =
          new StringBuilder("[YACSim] This model looks like a STEP-to-GLB intermediate export.\n");
      if (!wrapperChains.isEmpty()) {
        List<String> deepest = wrapperChains.get(0);
        for (List<String> chain : wrapperChains) {
          if (chain.size() > deepest.size()) {
            deepest = chain;
          }
        }
        sb.append("  Wrapper chains: ")
            .append(wrapperChains.size())
            .append(" (deepest ")
            .append(deepest.size())
            .append(" nodes: ")
            .append(examples(deepest, " -> "))
            .append(")\n");
      }
      if (!duplicateGenericNames.isEmpty()) {
        List<String> names =
            duplicateGenericNames.entrySet().stream()
                .map(e -> e.getKey() + " x" + e.getValue())
                .toList();
        sb.append("  Duplicate generic names: ")
            .append(names.size())
            .append(" (")
            .append(examples(names, ", "))
            .append(")\n");
      }
      if (!emptyLeafNodes.isEmpty()) {
        sb.append("  Empty leaf nodes: ")
            .append(emptyLeafNodes.size())
            .append(" (")
            .append(examples(emptyLeafNodes, ", "))
            .append(")\n");
      }
      sb.append("  Fix: Export GLB (GLTF/GLB format) directly from Onshape instead of exporting ")
          .append("STEP and converting it. Give parts and subassemblies clear names first.\n");
      return sb.toString();
    }

    private static String examples(List<String> values, String separator) {
      String shown =
          String.join(separator, values.subList(0, Math.min(MAX_EXAMPLES, values.size())));
      return values.size() > MAX_EXAMPLES ? shown + separator + "..." : shown;
    }
  }

  /**
   * Inspects a {@code .glb} or {@code .gltf} file.
   *
   * @param path Model file.
   * @return The findings.
   * @throws IOException If reading the file fails.
   * @throws CadMeshValidationException If the file is not {@code .glb}/{@code .gltf} or is
   *     malformed.
   */
  public static Report inspect(Path path) throws IOException {
    Objects.requireNonNull(path, "path");
    return switch (MeshFormat.fromPath(path)) {
      case GLB -> inspectJson(readGlbJson(path));
      case GLTF -> inspectJson(Files.readString(path, StandardCharsets.UTF_8));
      case STL, OBJ ->
          throw new CadMeshValidationException("Only .glb and .gltf have a node hierarchy: " + path);
    };
  }

  /**
   * Inspects glTF 2.0 JSON text. All nodes are checked, whether or not a scene uses them.
   *
   * @param gltfJson The glTF JSON.
   * @return The findings.
   * @throws CadMeshValidationException If the JSON or its node list is malformed.
   */
  public static Report inspectJson(String gltfJson) {
    Objects.requireNonNull(gltfJson, "gltfJson");
    Object root;
    try {
      root = MinimalJson.parse(gltfJson);
    } catch (IllegalArgumentException | IndexOutOfBoundsException e) {
      throw new CadMeshValidationException("Invalid glTF JSON.", e);
    }
    if (!(root instanceof Map<?, ?> gltf)) {
      throw new CadMeshValidationException("glTF root must be a JSON object.");
    }
    List<?> rawNodes = asList(gltf.get("nodes"), "nodes");
    int count = rawNodes.size();
    List<Map<?, ?>> nodes = new ArrayList<>(count);
    for (Object raw : rawNodes) {
      if (!(raw instanceof Map<?, ?> node)) {
        throw new CadMeshValidationException("Every glTF node must be a JSON object.");
      }
      nodes.add(node);
    }

    String[] names = new String[count];
    String[] labels = new String[count];
    int[] onlyChild = new int[count];
    boolean[] hasParent = new boolean[count];
    boolean[] wrapper = new boolean[count];
    Map<String, Integer> genericCounts = new LinkedHashMap<>();
    List<String> emptyLeaves = new ArrayList<>();

    for (int i = 0; i < count; i++) {
      Map<?, ?> node = nodes.get(i);
      names[i] = node.get("name") instanceof String s ? s.strip() : "";
      labels[i] = names[i].isEmpty() ? "<unnamed #" + i + ">" : names[i] + " #" + i;
      boolean generic = GENERIC_NAME.matcher(names[i]).matches();
      if (generic) {
        genericCounts.merge(names[i], 1, Integer::sum);
      }

      List<?> children = asList(node.get("children"), "children");
      for (Object child : children) {
        int c = childIndex(child, count);
        if (hasParent[c]) {
          throw new CadMeshValidationException("glTF node " + c + " has more than one parent.");
        }
        hasParent[c] = true;
        onlyChild[i] = c;
      }

      boolean hasContent =
          node.containsKey("mesh")
              || node.containsKey("camera")
              || node.containsKey("skin")
              || node.containsKey("extensions");
      if (!hasContent) {
        if (children.isEmpty()) {
          emptyLeaves.add(labels[i]);
        }
        wrapper[i] = children.size() == 1 && (names[i].isEmpty() || generic);
      }
    }

    genericCounts.values().removeIf(n -> n < 2);
    return new Report(findChains(labels, wrapper, onlyChild), genericCounts, emptyLeaves);
  }

  /** Iterative walk, so a very deep hierarchy cannot overflow the stack. */
  private static List<List<String>> findChains(String[] labels, boolean[] wrapper, int[] onlyChild) {
    boolean[] continuation = new boolean[labels.length];
    for (int i = 0; i < labels.length; i++) {
      if (wrapper[i]) {
        continuation[onlyChild[i]] = true;
      }
    }
    // Each node has at most one parent, so a walk that starts outside a cycle never enters one.
    List<List<String>> chains = new ArrayList<>();
    for (int start = 0; start < labels.length; start++) {
      if (!wrapper[start] || continuation[start]) {
        continue;
      }
      List<String> chain = new ArrayList<>();
      for (int i = start; wrapper[i]; i = onlyChild[i]) {
        chain.add(labels[i]);
      }
      if (chain.size() >= MIN_WRAPPER_CHAIN_DEPTH) {
        chains.add(chain);
      }
    }
    return chains;
  }

  private static List<?> asList(Object value, String field) {
    if (value == null) {
      return List.of();
    }
    if (value instanceof List<?> list) {
      return list;
    }
    throw new CadMeshValidationException("glTF \"" + field + "\" must be an array.");
  }

  private static int childIndex(Object value, int nodeCount) {
    if (value instanceof Number n) {
      double d = n.doubleValue();
      if (d >= 0 && d < nodeCount && d == Math.rint(d)) {
        return (int) d;
      }
    }
    throw new CadMeshValidationException("Invalid glTF child node index: " + value);
  }

  private static String readGlbJson(Path path) throws IOException {
    long fileSize = Files.size(path);
    if (fileSize < GLB_HEADER_BYTES) {
      throw new CadMeshValidationException("GLB file too small: " + path);
    }
    try (DataInputStream in = new DataInputStream(Files.newInputStream(path))) {
      byte[] header = new byte[GLB_HEADER_BYTES];
      in.readFully(header);
      ByteBuffer h = ByteBuffer.wrap(header).order(ByteOrder.LITTLE_ENDIAN);
      int magic = h.getInt();
      int version = h.getInt();
      h.getInt(); // total length
      int chunkLength = h.getInt();
      int chunkType = h.getInt();
      if (magic != GLB_MAGIC
          || version != 2
          || chunkType != GLB_JSON_CHUNK
          || chunkLength < 0
          || chunkLength > fileSize - GLB_HEADER_BYTES) {
        throw new CadMeshValidationException("Invalid GLB 2.0 header in file: " + path);
      }
      byte[] json = new byte[chunkLength];
      in.readFully(json);
      return new String(json, StandardCharsets.UTF_8);
    }
  }
}
