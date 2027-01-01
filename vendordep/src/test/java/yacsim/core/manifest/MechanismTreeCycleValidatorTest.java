// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.manifest;

import static org.junit.jupiter.api.Assertions.*;

import java.io.IOException;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import yacsim.core.manifest.MechanismTreeCycleValidator.Issue;
import yacsim.core.manifest.MechanismTreeCycleValidator.IssueType;
import yacsim.core.manifest.MechanismTreeCycleValidator.Report;

class MechanismTreeCycleValidatorTest {

  private static CadLinkManifest link(String name) {
    return new CadLinkManifest(name, null, 1.0, null, null, null, true);
  }

  private static CadJointManifest joint(String name, String parent, String child) {
    return new CadJointManifest(
        name,
        CadJointType.FIXED,
        parent,
        child,
        null,
        null,
        null,
        null,
        false,
        null,
        null,
        null,
        null,
        null,
        null,
        null,
        null);
  }

  private static Report validate(String chassis, List<String> links, CadJointManifest... joints) {
    return MechanismTreeCycleValidator.validate(
        new CadRobotManifest(
            null,
            "TreeTest",
            null,
            null,
            null,
            false,
            false,
            false,
            Optional.ofNullable(chassis).map(MechanismTreeCycleValidatorTest::link),
            links.stream().map(MechanismTreeCycleValidatorTest::link).toList(),
            Arrays.asList(joints),
            null));
  }

  private static List<IssueType> types(Report report) {
    return report.issues().stream().map(Issue::type).toList();
  }

  @Test
  void acceptsBranchingTreeWithVirtualLink() {
    Report report =
        validate(
            "Chassis",
            List.of("Turret", "Hood", "Arm"),
            joint("Turret", "Chassis", "Turret"),
            joint("Hood", "Turret", "Hood"),
            joint("Arm", "Chassis", "Arm"),
            joint("Roller", "Arm", "VirtualRoller"));

    assertTrue(report.isValid(), () -> report.issues().toString());
  }

  @Test
  void acceptsEmptyManifestAndOmittedChassisLink() {
    assertTrue(validate(null, List.of()).isValid());
    assertTrue(validate(null, List.of("Arm"), joint("Arm", "Chassis", "Arm")).isValid());
  }

  @Test
  void treatsChassisAsAliasForDeclaredRootName() {
    Report report =
        validate(
            "base_link",
            List.of("Arm", "Elevator"),
            joint("Arm", "Chassis", "Arm"),
            joint("Elevator", "base_link", "Elevator"));

    assertTrue(report.isValid(), () -> report.issues().toString());
  }

  @Test
  void detectsCycleDetachedFromRoot() {
    Report report =
        validate(
            "Chassis",
            List.of("A", "B", "C"),
            joint("ja", "C", "A"),
            joint("jb", "A", "B"),
            joint("jc", "B", "C"));

    assertEquals(List.of(IssueType.CYCLE), types(report));
    assertEquals(List.of("C", "A", "B", "C"), report.issues().get(0).names());
  }

  @Test
  void detectsSelfParentedLink() {
    Report report = validate("Chassis", List.of("Arm"), joint("Arm", "Arm", "Arm"));

    assertEquals(List.of(IssueType.CYCLE), types(report));
    assertEquals(List.of("Arm", "Arm"), report.issues().get(0).names());
  }

  @Test
  void detectsLinkWithoutParentJoint() {
    Report report =
        validate("Chassis", List.of("Arm", "Loose"), joint("Arm", "Chassis", "Arm"));

    assertEquals(List.of(IssueType.ORPHAN_LINK), types(report));
    assertEquals(List.of("Loose"), report.issues().get(0).names());
  }

  @Test
  void detectsJointWithUnknownParent() {
    Report report = validate("Chassis", List.of("Hood"), joint("Hood", "Turrret", "Hood"));

    assertEquals(List.of(IssueType.ORPHAN_LINK), types(report));
    assertEquals(List.of("Turrret"), report.issues().get(0).names());
  }

  @Test
  void detectsChassisUsedAsChild() {
    Report report =
        validate(
            "Chassis",
            List.of("Arm"),
            joint("Arm", "Chassis", "Arm"),
            joint("Back", "Arm", "Chassis"));

    assertEquals(List.of(IssueType.MISSING_ROOT, IssueType.CYCLE), types(report));
  }

  @Test
  void detectsMissingRootWhenNothingAttachesToChassis() {
    Report report = validate(null, List.of("Hood"), joint("Hood", "Turret", "Hood"));

    assertEquals(List.of(IssueType.MISSING_ROOT, IssueType.ORPHAN_LINK), types(report));
  }

  @Test
  void detectsDuplicateJointNamesUsingForgivingLookupRules() {
    Report report =
        validate(
            "Chassis",
            List.of("A", "B", "C"),
            joint("IntakeArm", "Chassis", "A"),
            joint("IntakeArm", "Chassis", "B"),
            joint("intake_arm", "Chassis", "C"));

    assertEquals(
        List.of(IssueType.DUPLICATE_JOINT_NAME, IssueType.DUPLICATE_JOINT_NAME), types(report));
    assertEquals(List.of("IntakeArm", "intake_arm"), report.issues().get(1).names());
  }

  @Test
  void detectsLinkWithTwoParentJoints() {
    Report report =
        validate(
            "Chassis",
            List.of("A", "B"),
            joint("ja", "Chassis", "A"),
            joint("jb", "Chassis", "B"),
            joint("extra", "A", "B"));

    assertEquals(List.of(IssueType.MULTIPLE_PARENTS), types(report));
  }

  @Test
  void checksShippedExampleManifests() throws IOException {
    Path examples = Path.of("..", "examples", "commands3");
    Report gears =
        MechanismTreeCycleValidator.validate(
            CadManifestLoader.loadJson(
                examples.resolve(
                    "gears_2181_2027/src/main/deploy/yacsim/gears2181/yacsim-robot.json")));
    Report darwin =
        MechanismTreeCycleValidator.validate(
            CadManifestLoader.loadJson(
                examples.resolve(
                    "darwin_6328_manifest_2027/src/main/deploy/yacsim/darwin/yacsim-robot.json")));

    assertTrue(gears.isValid(), () -> gears.issues().toString());
    // FrontHopper is a coupled linkage that robot code poses by link name, so it has no joint.
    assertEquals(List.of(IssueType.ORPHAN_LINK), types(darwin));
    assertEquals(List.of("FrontHopper"), darwin.issues().get(0).names());
  }
}
