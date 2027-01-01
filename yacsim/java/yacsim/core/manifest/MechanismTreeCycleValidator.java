// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.manifest;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;

/**
 * Checks that the joints of a {@link CadRobotManifest} form one tree rooted at the chassis.
 *
 * <p>The root is the declared {@link CadRobotManifest#chassis()} link. The name {@code "Chassis"}
 * (any case) always means the root too, because manifests may omit the chassis link and joints
 * default to that parent. A joint child does not need a {@link CadLinkManifest}, since virtual
 * links have no entry.
 *
 * <p>This check is stricter than {@code CadRobotConfig.fromManifest}, which places a link without a
 * joint on the chassis. Such a link is reported here as {@link IssueType#ORPHAN_LINK}.
 *
 * <p>Intended for tests and startup checks, not for periodic loops.
 */
public final class MechanismTreeCycleValidator {
  private static final String DEFAULT_ROOT = "Chassis";

  private MechanismTreeCycleValidator() {}

  /** Kind of problem found in a mechanism tree. */
  public enum IssueType {
    /** Following parent to child links leads back to the starting link. */
    CYCLE,
    /** A link has no parent joint, or a joint names a parent that does not exist. */
    ORPHAN_LINK,
    /** The chassis is the child of a joint, or nothing is attached to a chassis. */
    MISSING_ROOT,
    /** Two joints have the same name after {@link CadRobotManifest#normalizeName(String)}. */
    DUPLICATE_JOINT_NAME,
    /** A link is the child of more than one joint, so the graph is not a tree. */
    MULTIPLE_PARENTS
  }

  /**
   * One problem found in a mechanism tree.
   *
   * @param type Kind of problem.
   * @param names Link names involved, or joint names for {@link IssueType#DUPLICATE_JOINT_NAME}. A
   *     cycle lists its links from parent to child and repeats the first link at the end.
   * @param message Human-readable description.
   */
  public record Issue(IssueType type, List<String> names, String message) {
    /** Compact constructor copying the name list. */
    public Issue {
      Objects.requireNonNull(type, "type");
      Objects.requireNonNull(message, "message");
      names = List.copyOf(names);
    }
  }

  /**
   * Result of {@link #validate(CadRobotManifest)}.
   *
   * @param issues Problems found, empty for a valid tree.
   */
  public record Report(List<Issue> issues) {
    /** Compact constructor copying the issue list. */
    public Report {
      issues = List.copyOf(issues);
    }

    /** @return {@code true} if no problems were found. */
    public boolean isValid() {
      return issues.isEmpty();
    }
  }

  /**
   * Validates the joint hierarchy of a manifest. Every independent problem is collected instead of
   * stopping at the first one. Tangled cycles that share links are reported at least once, not
   * enumerated one by one.
   *
   * @param manifest Manifest to check.
   * @return Report of all problems found.
   */
  public static Report validate(CadRobotManifest manifest) {
    Objects.requireNonNull(manifest, "manifest");
    String root = manifest.chassis().map(CadLinkManifest::name).orElse(DEFAULT_ROOT);
    List<Issue> issues = new ArrayList<>();

    Map<String, String> jointNames = new LinkedHashMap<>();
    Map<String, List<String>> childrenByParent = new LinkedHashMap<>();
    Map<String, List<String>> jointsByChild = new LinkedHashMap<>();
    for (CadJointManifest joint : manifest.joints()) {
      String first =
          jointNames.putIfAbsent(CadRobotManifest.normalizeName(joint.name()), joint.name());
      if (first != null) {
        issues.add(
            new Issue(
                IssueType.DUPLICATE_JOINT_NAME,
                List.of(first, joint.name()),
                "Joint names '" + first + "' and '" + joint.name() + "' are duplicates."));
      }
      String parent = canonical(joint.parentLink(), root);
      String child = canonical(joint.childLink(), root);
      childrenByParent.computeIfAbsent(parent, k -> new ArrayList<>()).add(child);
      jointsByChild.computeIfAbsent(child, k -> new ArrayList<>()).add(joint.name());
    }

    checkRoot(manifest, root, childrenByParent, jointsByChild, issues);
    checkOrphans(manifest, root, childrenByParent, jointsByChild, issues);

    jointsByChild.forEach(
        (child, joints) -> {
          if (joints.size() > 1) {
            issues.add(
                new Issue(
                    IssueType.MULTIPLE_PARENTS,
                    List.of(child),
                    "Link '" + child + "' is the child of several joints: " + joints));
          }
        });

    Set<String> done = new LinkedHashSet<>();
    for (String link : childrenByParent.keySet()) {
      findCycles(link, childrenByParent, new ArrayList<>(), done, issues);
    }
    return new Report(issues);
  }

  private static String canonical(String link, String root) {
    return link.equalsIgnoreCase(DEFAULT_ROOT) ? root : link;
  }

  private static void checkRoot(
      CadRobotManifest manifest,
      String root,
      Map<String, List<String>> childrenByParent,
      Map<String, List<String>> jointsByChild,
      List<Issue> issues) {
    if (jointsByChild.containsKey(root)) {
      issues.add(
          new Issue(
              IssueType.MISSING_ROOT,
              List.of(root),
              "Root link '" + root + "' is the child of joints: " + jointsByChild.get(root)));
      return;
    }
    boolean hasMechanisms = !manifest.links().isEmpty() || !manifest.joints().isEmpty();
    if (manifest.chassis().isEmpty() && hasMechanisms && !childrenByParent.containsKey(root)) {
      issues.add(
          new Issue(
              IssueType.MISSING_ROOT,
              List.of(root),
              "No chassis link is declared and no joint has parent '" + root + "'."));
    }
  }

  private static void checkOrphans(
      CadRobotManifest manifest,
      String root,
      Map<String, List<String>> childrenByParent,
      Map<String, List<String>> jointsByChild,
      List<Issue> issues) {
    Set<String> declared = new LinkedHashSet<>();
    for (CadLinkManifest link : manifest.links()) {
      declared.add(canonical(link.name(), root));
    }
    for (String link : declared) {
      if (!link.equals(root) && !jointsByChild.containsKey(link)) {
        issues.add(
            new Issue(
                IssueType.ORPHAN_LINK,
                List.of(link),
                "Link '" + link + "' is not the child of any joint."));
      }
    }
    for (String parent : childrenByParent.keySet()) {
      if (!parent.equals(root)
          && !declared.contains(parent)
          && !jointsByChild.containsKey(parent)) {
        issues.add(
            new Issue(
                IssueType.ORPHAN_LINK,
                List.of(parent),
                "Parent link '"
                    + parent
                    + "' does not exist; orphaned children: "
                    + childrenByParent.get(parent)));
      }
    }
  }

  /** Depth-first search; {@code path} holds the links currently being visited. */
  private static void findCycles(
      String link,
      Map<String, List<String>> childrenByParent,
      List<String> path,
      Set<String> done,
      List<Issue> issues) {
    if (done.contains(link)) {
      return;
    }
    int start = path.indexOf(link);
    if (start >= 0) {
      List<String> cycle = new ArrayList<>(path.subList(start, path.size()));
      cycle.add(link);
      issues.add(
          new Issue(IssueType.CYCLE, cycle, "Joint cycle: " + String.join(" -> ", cycle)));
      return;
    }
    path.add(link);
    for (String child : childrenByParent.getOrDefault(link, List.of())) {
      findCycles(child, childrenByParent, path, done, issues);
    }
    path.remove(path.size() - 1);
    done.add(link);
  }
}
