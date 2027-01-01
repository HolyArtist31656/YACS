// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.model;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.cad.CadAssetConfig;
import yacsim.core.manifest.CadJointManifest;
import yacsim.core.manifest.CadJointType;
import yacsim.core.manifest.CadLinkManifest;
import yacsim.core.manifest.CadRobotManifest;
import yacsim.core.physics.BoundingBox3d;
import yacsim.core.physics.CadMassProperties;

class RobotConfigSanityValidatorTest {

  private static CadMassProperties mass(double massKg, double moi) {
    return new CadMassProperties(0.01, massKg, new Translation3d(), moi, moi, moi);
  }

  private static CadLinkManifest link(String name, CadMassProperties props) {
    return new CadLinkManifest(
        name, null, 1.0, null, List.of(), Optional.ofNullable(props), true);
  }

  private static CadJointManifest fixedJoint(String name, double moi) {
    return new CadJointManifest(
        name,
        CadJointType.FIXED,
        "Chassis",
        name,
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
        OptionalDouble.of(moi));
  }

  private static CadRobotManifest manifest(
      List<CadLinkManifest> links, List<CadJointManifest> joints) {
    return new CadRobotManifest(
        null,
        "TestBot",
        Optional.empty(),
        OptionalDouble.empty(),
        OptionalDouble.empty(),
        false,
        false,
        false,
        Optional.empty(),
        links,
        joints,
        List.of());
  }

  private static CadAssetConfig asset() {
    return new CadAssetConfig(Path.of("part.glb"));
  }

  private static long count(
      RobotConfigSanityValidator.Report report, RobotConfigSanityValidator.Code code) {
    return report.issues().stream().filter(i -> i.code() == code).count();
  }

  @Test
  void acceptsSaneConfiguration() {
    CadRobotConfig config =
        new CadRobotConfig("TestBot")
            .withChassisAsset(asset().withMassPropertiesOverride(mass(50.0, 4.0)))
            .addComponent(new CadComponentConfig("Arm", asset().withMassOverrideKg(5.0)))
            .addComponent(new CadComponentConfig("Hood", asset()))
            .withExtensionMargin(0.0, 1.5);

    RobotConfigSanityValidator.Report report = RobotConfigSanityValidator.validate(config);

    assertTrue(report.isValid(), () -> report.issues().toString());
    assertDoesNotThrow(report::throwIfInvalid);
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY, 500.0})
  void rejectsBadLinkMass(double massKg) {
    RobotConfigSanityValidator.Report report =
        RobotConfigSanityValidator.validate(
            manifest(List.of(link("Arm", mass(massKg, 1.0))), List.of()));

    assertTrue(count(report, RobotConfigSanityValidator.Code.INVALID_MASS) >= 1);
    assertThrows(IllegalStateException.class, report::throwIfInvalid);
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY, 500.0})
  void rejectsBadLinkInertiaOnEveryAxis(double moi) {
    RobotConfigSanityValidator.Report report =
        RobotConfigSanityValidator.validate(
            manifest(List.of(link("Arm", mass(5.0, moi))), List.of()));

    assertEquals(3, count(report, RobotConfigSanityValidator.Code.INVALID_MOI));
  }

  @ParameterizedTest
  @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, 500.0})
  void rejectsBadJointInertia(double moi) {
    RobotConfigSanityValidator.Report report =
        RobotConfigSanityValidator.validate(
            manifest(List.of(), List.of(fixedJoint("Wrist", moi))));

    assertEquals(1, count(report, RobotConfigSanityValidator.Code.INVALID_MOI));
  }

  @Test
  void rejectsExcessiveTotalMass() {
    RobotConfigSanityValidator.Report report =
        RobotConfigSanityValidator.validate(
            manifest(
                List.of(link("A", mass(60.0, 1.0)), link("B", mass(60.0, 1.0))), List.of()));

    assertEquals(1, report.issues().size());
    assertEquals("robot", report.issues().get(0).subject());
  }

  @Test
  void countsManifestBackedAssetsOnce() {
    CadMassProperties props = mass(60.0, 1.0);
    CadLinkManifest arm =
        new CadLinkManifest("Arm", "arm.glb", 1.0, null, List.of(), Optional.of(props), true);
    CadRobotConfig config =
        CadRobotConfig.fromManifest(manifest(List.of(arm), List.of()), Path.of("."));

    RobotConfigSanityValidator.Report report = RobotConfigSanityValidator.validate(config);

    assertTrue(report.isValid(), () -> report.issues().toString());
  }

  @Test
  void rejectsBadMassOnCodeDefinedComponent() {
    CadRobotConfig config =
        new CadRobotConfig("TestBot")
            .addComponent(
                new CadComponentConfig(
                    "Arm", asset().withMassPropertiesOverride(mass(-2.0, 1.0))));

    RobotConfigSanityValidator.Report report = RobotConfigSanityValidator.validate(config);

    assertEquals(1, count(report, RobotConfigSanityValidator.Code.INVALID_MASS));
  }

  @Test
  void detectsDuplicateComponentIdsIgnoringCaseAndSeparators() {
    CadRobotConfig config =
        new CadRobotConfig("TestBot")
            .addComponent(new CadComponentConfig("Left Arm", asset()))
            .addComponent(new CadComponentConfig("left_arm", asset()))
            .addComponent(new CadComponentConfig("chassis", asset()));

    RobotConfigSanityValidator.Report report = RobotConfigSanityValidator.validate(config);

    assertEquals(2, count(report, RobotConfigSanityValidator.Code.DUPLICATE_ID));
  }

  @Test
  void detectsDuplicateLinkAndJointIds() {
    RobotConfigSanityValidator.Report report =
        RobotConfigSanityValidator.validate(
            manifest(
                List.of(link("Hood", null), link("Hood", null)),
                List.of(fixedJoint("Wrist", 1.0), fixedJoint("yacsim_wrist", 1.0))));

    assertEquals(2, count(report, RobotConfigSanityValidator.Code.DUPLICATE_ID));
  }

  @Test
  void allowsJointToShareItsChildLinkName() {
    RobotConfigSanityValidator.Report report =
        RobotConfigSanityValidator.validate(
            manifest(List.of(link("Hood", null)), List.of(fixedJoint("Hood", 1.0))));

    assertTrue(report.isValid(), () -> report.issues().toString());
  }

  @Test
  void detectsDuplicateRollerNames() {
    CadRobotConfig config =
        new CadRobotConfig("TestBot")
            .addRollerTelemetry("Flywheel", () -> null, 0.05)
            .addRollerTelemetry("Flywheel", () -> null, 0.05);

    RobotConfigSanityValidator.Report report = RobotConfigSanityValidator.validate(config);

    assertEquals(1, count(report, RobotConfigSanityValidator.Code.DUPLICATE_ID));
  }

  @Test
  void rejectsNonFiniteExtensionLimits() {
    CadRobotConfig config =
        new CadRobotConfig("TestBot")
            .withExtensionMargin(Double.NaN, Double.POSITIVE_INFINITY)
            .withExtensionEnvelope(new BoundingBox3d(0.0, 0.0, 0.0, 1.0, 1.0, 0.0));

    RobotConfigSanityValidator.Report report = RobotConfigSanityValidator.validate(config);

    assertEquals(3, count(report, RobotConfigSanityValidator.Code.INVALID_DIMENSION));
  }

  @Test
  void acceptsBumpersLargerThanFrame() {
    assertTrue(
        RobotConfigSanityValidator.validateDimensions(0.70, 0.70, 0.85, 0.85).isValid());
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.0, -0.5, Double.NaN, Double.POSITIVE_INFINITY, 33.0})
  void rejectsBadFrameDimension(double frameLength) {
    RobotConfigSanityValidator.Report report =
        RobotConfigSanityValidator.validateDimensions(frameLength, 0.70, 0.85, 0.85);

    assertTrue(count(report, RobotConfigSanityValidator.Code.INVALID_DIMENSION) >= 1);
  }

  @Test
  void rejectsBumpersNotLargerThanFrame() {
    RobotConfigSanityValidator.Report report =
        RobotConfigSanityValidator.validateDimensions(0.85, 0.90, 0.85, 0.80);

    assertEquals(2, count(report, RobotConfigSanityValidator.Code.INVALID_DIMENSION));
  }

  @Test
  void rejectsInvalidLimits() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new RobotConfigSanityValidator.Limits(Double.NaN, 50.0, 2.0));
  }
}
