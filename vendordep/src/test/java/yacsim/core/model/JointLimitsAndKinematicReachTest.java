// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.model;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import yacsim.core.manifest.CadJointManifest;
import yacsim.core.manifest.CadJointType;
import yacsim.core.manifest.CadManifestLoader;
import yacsim.core.manifest.CadRobotManifest;
import yacsim.core.yams.MotionAxis;
import yacsim.core.yams.YamsMechanismBridge;

/**
 * Joint limit, continuous-wrap, and reach checks for the joint model consumed by {@link
 * CadRobotConfig}. Tests marked {@link Disabled} describe validation that the production types do
 * not perform yet.
 */
class JointLimitsAndKinematicReachTest {
  private static final double EPSILON = 1e-9;
  private static final Translation3d PIVOT = new Translation3d(0.2, -0.1, 0.5);
  private static final Translation3d PROBE = new Translation3d(1.0, 2.0, 3.0);

  // ---- Limit ordering ----

  @Test
  void shippedExampleManifestHasOrderedFiniteNestedLimits() throws IOException {
    CadRobotManifest manifest =
        CadManifestLoader.loadJson(
            Path.of(
                "..",
                "examples",
                "commands3",
                "darwin_6328_manifest_2027",
                "src",
                "main",
                "deploy",
                "yacsim",
                "darwin",
                "yacsim-robot.json"));

    int bounded = 0;
    for (CadJointManifest joint : manifest.joints()) {
      if (joint.type() != CadJointType.REVOLUTE && joint.type() != CadJointType.PRISMATIC) {
        continue;
      }
      bounded++;
      double min = joint.minLimit().orElseThrow();
      double max = joint.maxLimit().orElseThrow();
      double softMin = joint.softMinLimit().orElseThrow();
      double softMax = joint.softMaxLimit().orElseThrow();
      double start = joint.startingPosition().orElseThrow();

      assertTrue(Double.isFinite(min) && Double.isFinite(max), joint.name());
      assertTrue(min <= softMin, joint.name());
      assertTrue(softMin <= softMax, joint.name());
      assertTrue(softMax <= max, joint.name());
      assertTrue(min <= start && start <= max, joint.name());
    }
    assertEquals(3, bounded);
  }

  @ParameterizedTest
  @CsvSource({
    "revolute, -1.5, 1.5",
    "revolute, 0.25, 0.25",
    "prismatic, 0.0, 1.2",
    "prismatic, 0.4, 0.4"
  })
  void orderedAndDegenerateLimitsArePreserved(String type, double min, double max) {
    CadJointManifest joint = jsonJoint(type, limits(min, max));

    assertEquals(min, joint.minLimit().orElseThrow(), EPSILON);
    assertEquals(max, joint.maxLimit().orElseThrow(), EPSILON);
    assertTrue(joint.minLimit().getAsDouble() <= joint.maxLimit().getAsDouble());
  }

  @Test
  void softAndStartingValuesFallBackToHardLimits() {
    CadJointManifest arm = jsonJoint("revolute", limits(-0.5, 1.0));
    assertEquals(-0.5, arm.softMinLimitAngle().in(Radians), EPSILON);
    assertEquals(1.0, arm.softMaxLimitAngle().in(Radians), EPSILON);
    assertEquals(-0.5, arm.startingAngle().in(Radians), EPSILON);

    CadJointManifest lift = jsonJoint("prismatic", limits(0.1, 0.9));
    assertEquals(0.1, lift.softMinLimitDistance().in(Meters), EPSILON);
    assertEquals(0.9, lift.softMaxLimitDistance().in(Meters), EPSILON);
    assertEquals(0.1, lift.startingDistance().in(Meters), EPSILON);
  }

  @Test
  void missingLimitsAreReportedInsteadOfDefaulted() {
    CadJointManifest joint = jsonJoint("revolute", "");

    assertThrows(IllegalStateException.class, joint::minLimitAngle);
    assertThrows(IllegalStateException.class, joint::maxLimitAngle);
    assertThrows(IllegalStateException.class, joint::softMinLimitAngle);
    assertThrows(IllegalStateException.class, joint::startingAngle);
    assertThrows(IllegalStateException.class, joint::minLimitDistance);
    assertThrows(IllegalStateException.class, joint::maxLimitDistance);
  }

  // ---- Continuous joints ----

  @ParameterizedTest
  @ValueSource(strings = {"X", "Y", "Z"})
  void continuousJointPoseRepeatsEveryFullTurn(String axisName) {
    MotionAxis axis = MotionAxis.valueOf(axisName);
    AtomicReference<Angle> angle = new AtomicReference<>();
    var supplier = YamsMechanismBridge.fromSpinningWheel(angle::get, PIVOT, axis);

    for (double base : new double[] {-3.0, -0.7, 0.0, 1.2, Math.PI}) {
      angle.set(Radians.of(base));
      Pose3d reference = supplier.get();
      for (int turns : new int[] {-100, -1, 1, 100}) {
        angle.set(Radians.of(base + turns * 2.0 * Math.PI));
        assertSamePose(reference, supplier.get());
      }
    }
  }

  @Test
  void urdfContinuousJointHasNoPositionLimits(@TempDir Path dir) throws IOException {
    CadJointManifest joint = urdfJoint(dir, "continuous", "<limit effort=\"5\" velocity=\"600\"/>");

    assertEquals(CadJointType.CONTINUOUS, joint.type());
    assertTrue(joint.minLimit().isEmpty());
    assertTrue(joint.maxLimit().isEmpty());
  }

  // ---- Velocity / effort ----

  // CadJointManifest has no velocity or effort fields, so there is no finiteness to assert. This
  // only checks that those URDF attributes, finite or not, do not leak into the position limits.
  @ParameterizedTest
  @CsvSource({"40, 3.0", "0, 0", "-1, -1", "NaN, Infinity"})
  void urdfVelocityAndEffortDoNotAffectPositionLimits(
      String effort, String velocity, @TempDir Path dir) throws IOException {
    CadJointManifest joint =
        urdfJoint(
            dir,
            "revolute",
            "<limit lower=\"-1.0\" upper=\"2.0\" effort=\""
                + effort
                + "\" velocity=\""
                + velocity
                + "\"/>");

    assertEquals(-1.0, joint.minLimit().orElseThrow(), EPSILON);
    assertEquals(2.0, joint.maxLimit().orElseThrow(), EPSILON);
  }

  // ---- Kinematic reach ----

  @Test
  void revoluteReachStaysAtLinkLengthAcrossLimitRange() {
    CadJointManifest joint = jsonJoint("revolute", limits(-1.0, 2.0) + ",\"lengthMeters\":0.32");
    AtomicReference<Angle> angle = new AtomicReference<>();
    var supplier = YamsMechanismBridge.fromAngleSupplier(angle::get, PIVOT, MotionAxis.Y);
    Translation3d tipInLink = new Translation3d(joint.length().in(Meters), 0.0, 0.0);

    for (int i = 0; i <= 20; i++) {
      double min = joint.minLimit().getAsDouble();
      double max = joint.maxLimit().getAsDouble();
      double rad = min + (max - min) * i / 20.0;
      angle.set(Radians.of(rad));
      Pose3d pose = supplier.get();
      Translation3d tip = pose.getTranslation().plus(tipInLink.rotateBy(pose.getRotation()));

      assertEquals(0.32, tip.getDistance(PIVOT), EPSILON);
      assertEquals(PIVOT.getX() + 0.32 * Math.cos(rad), tip.getX(), EPSILON);
      assertEquals(PIVOT.getZ() - 0.32 * Math.sin(rad), tip.getZ(), EPSILON);
    }
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void prismaticReachSpansExactlyTheTravelRange(boolean inverted) {
    CadJointManifest joint = jsonJoint("prismatic", limits(0.3, 0.65));
    AtomicReference<Distance> extension = new AtomicReference<>();
    var supplier =
        YamsMechanismBridge.fromDistanceSupplier(extension::get, PIVOT, MotionAxis.Z, inverted);
    double sign = inverted ? -1.0 : 1.0;

    extension.set(joint.minLimitDistance());
    Translation3d low = supplier.get().getTranslation();
    extension.set(joint.maxLimitDistance());
    Translation3d high = supplier.get().getTranslation();

    assertEquals(PIVOT.getZ() + sign * 0.3, low.getZ(), EPSILON);
    assertEquals(PIVOT.getZ() + sign * 0.65, high.getZ(), EPSILON);
    assertEquals(0.35, low.getDistance(high), EPSILON);
  }

  // ---- Rejection that exists today ----

  @ParameterizedTest
  @ValueSource(strings = {"lengthMeters", "wheelRadiusMeters", "momentOfInertiaKgM2"})
  void nonPositiveJointDimensionsAreRejected(String field) {
    for (String value : new String[] {"0.0", "-0.1"}) {
      assertThrows(
          IllegalArgumentException.class,
          () -> jsonJoint("revolute", "\"" + field + "\":" + value));
    }
  }

  @ParameterizedTest
  @ValueSource(strings = {"NaN", "Infinity", "-Infinity"})
  void jsonNonFiniteLimitLiteralsAreRejected(String literal) {
    assertThrows(
        IllegalArgumentException.class, () -> jsonJoint("revolute", "\"minLimit\":" + literal));
  }

  @Test
  void unsupportedTypesAndAxesAreRejected() {
    assertThrows(IllegalArgumentException.class, () -> jsonJoint("planar", ""));
    assertThrows(IllegalArgumentException.class, () -> jsonJoint("floating", ""));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            CadManifestLoader.parseJson(
                "{\"robotName\":\"R\",\"joints\":[{\"name\":\"J\",\"type\":\"revolute\"}]}"));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            CadManifestLoader.parseJson(
                "{\"robotName\":\"R\",\"joints\":"
                    + "[{\"name\":\"J\",\"type\":\"revolute\",\"axis\":\"W\"}]}"));
  }

  @Test
  void invalidModelConfigRangesAreRejected() {
    for (double radius : new double[] {0.0, -0.05}) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new CadRollerTelemetryConfig("Roller", () -> RadiansPerSecond.of(1.0), radius));
    }
    CadRobotConfig config = new CadRobotConfig("R");
    assertThrows(IllegalArgumentException.class, () -> config.withExtensionMargin(-0.1, 1.0));
    assertThrows(IllegalArgumentException.class, () -> config.withExtensionMargin(0.1, 0.0));
    assertThrows(IllegalArgumentException.class, () -> config.withExtensionMargin(0.1, -1.0));
  }

  // ---- Known validation gaps ----

  @Disabled("Gap: CadJointManifest accepts minLimit > maxLimit")
  @ParameterizedTest
  @ValueSource(strings = {"revolute", "prismatic"})
  void invertedHardLimitsAreRejected(String type) {
    assertThrows(IllegalArgumentException.class, () -> jsonJoint(type, limits(1.0, -1.0)));
  }

  @Disabled("Gap: soft limits are not checked against each other or the hard limits")
  @ParameterizedTest
  @CsvSource({"0.5, -0.5", "-2.0, 0.5", "-0.5, 2.0"})
  void invalidSoftLimitsAreRejected(double softMin, double softMax) {
    String fields =
        limits(-1.0, 1.0) + ",\"softMinLimit\":" + softMin + ",\"softMaxLimit\":" + softMax;
    assertThrows(IllegalArgumentException.class, () -> jsonJoint("revolute", fields));
  }

  @Disabled("Gap: overflowing JSON numbers such as 1e999 load as infinite limits")
  @Test
  void overflowingJsonLimitsAreRejected() {
    assertThrows(IllegalArgumentException.class, () -> jsonJoint("revolute", "\"maxLimit\":1e999"));
  }

  @Disabled("Gap: URDF NaN and Infinity position limits are accepted")
  @ParameterizedTest
  @ValueSource(strings = {"NaN", "Infinity"})
  void urdfNonFiniteLimitsAreRejected(String value, @TempDir Path dir) {
    assertThrows(
        IllegalArgumentException.class,
        () -> urdfJoint(dir, "revolute", "<limit lower=\"0\" upper=\"" + value + "\"/>"));
  }

  // ---- Helpers ----

  private static String limits(double min, double max) {
    return String.format(Locale.ROOT, "\"minLimit\":%s,\"maxLimit\":%s", min, max);
  }

  private static CadJointManifest jsonJoint(String type, String extraFields) {
    String extra = extraFields.isEmpty() ? "" : "," + extraFields;
    return CadManifestLoader.parseJson(
            "{\"robotName\":\"R\",\"joints\":[{\"name\":\"J\",\"type\":\""
                + type
                + "\",\"axis\":\"Y\""
                + extra
                + "}]}")
        .getJoint("J");
  }

  private static CadJointManifest urdfJoint(Path dir, String type, String limitElement)
      throws IOException {
    Path urdf = dir.resolve("robot.urdf");
    Files.writeString(
        urdf,
        "<robot name=\"R\"><link name=\"base\"/><link name=\"arm\"/>"
            + "<joint name=\"J\" type=\""
            + type
            + "\"><parent link=\"base\"/><child link=\"arm\"/><axis xyz=\"0 1 0\"/>"
            + limitElement
            + "</joint></robot>",
        StandardCharsets.UTF_8);
    return CadManifestLoader.loadUrdf(urdf).getJoint("J");
  }

  private static void assertSamePose(Pose3d expected, Pose3d actual) {
    assertEquals(0.0, expected.getTranslation().getDistance(actual.getTranslation()), EPSILON);
    // Compare rotated vectors so the quaternion double cover (q and -q) does not matter.
    assertEquals(
        0.0,
        PROBE.rotateBy(expected.getRotation()).getDistance(PROBE.rotateBy(actual.getRotation())),
        EPSILON);
  }
}
