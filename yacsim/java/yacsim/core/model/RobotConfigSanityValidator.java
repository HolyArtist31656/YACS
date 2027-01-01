// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.model;

import java.util.ArrayList;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import yacsim.core.cad.CadAssetConfig;
import yacsim.core.manifest.CadJointManifest;
import yacsim.core.manifest.CadLinkManifest;
import yacsim.core.manifest.CadRobotManifest;
import yacsim.core.physics.BoundingBox3d;
import yacsim.core.physics.CadMassProperties;

/**
 * Opt-in sanity checks for robot configurations: mass and inertia bounds, frame, bumper and
 * extension dimensions, and duplicate mechanism IDs.
 *
 * <p>Every problem is collected into a {@link Report}; nothing is thrown unless {@link
 * Report#throwIfInvalid()} is called. The limits are plausibility limits that catch unit mistakes
 * (pounds, millimeters, inches). They are not game rules.
 */
public final class RobotConfigSanityValidator {

  /** Category of a reported problem. */
  public enum Code {
    INVALID_MASS,
    INVALID_MOI,
    INVALID_DIMENSION,
    DUPLICATE_ID
  }

  /**
   * One problem found in a configuration.
   *
   * @param code Problem category.
   * @param subject Name of the offending link, joint, component, or dimension.
   * @param message Human-readable explanation.
   */
  public record Issue(Code code, String subject, String message) {}

  /**
   * Upper plausibility bounds. All lower bounds are fixed: values must be finite and positive.
   *
   * @param maxMassKg Largest plausible mass of one part and of the whole robot in kilograms.
   * @param maxMoiKgM2 Largest plausible moment of inertia in kg*m^2.
   * @param maxDimensionMeters Largest plausible frame, bumper, margin, or height in meters.
   */
  public record Limits(double maxMassKg, double maxMoiKgM2, double maxDimensionMeters) {
    /** Compact constructor rejecting non-finite or non-positive limits. */
    public Limits {
      if (!isPositive(maxMassKg) || !isPositive(maxMoiKgM2) || !isPositive(maxDimensionMeters)) {
        throw new IllegalArgumentException("Limits must be finite and positive.");
      }
    }

    /** @return Default limits: 100 kg, 50 kg*m^2, and 2.0 m. */
    public static Limits defaults() {
      return new Limits(100.0, 50.0, 2.0);
    }
  }

  /**
   * Result of a validation pass.
   *
   * @param issues Every problem found, in discovery order.
   */
  public record Report(List<Issue> issues) {
    /** Compact constructor copying the issue list. */
    public Report {
      issues = List.copyOf(issues);
    }

    /** @return {@code true} if no problem was found. */
    public boolean isValid() {
      return issues.isEmpty();
    }

    /**
     * Throws if any problem was found.
     *
     * @throws IllegalStateException Listing every problem.
     */
    public void throwIfInvalid() {
      if (isValid()) {
        return;
      }
      StringBuilder sb = new StringBuilder("Robot configuration is invalid:");
      for (Issue issue : issues) {
        sb.append("\n  ").append(issue.code()).append(": ").append(issue.message());
      }
      throw new IllegalStateException(sb.toString());
    }
  }

  private RobotConfigSanityValidator() {}

  /**
   * Validates a robot configuration with {@link Limits#defaults()}.
   *
   * @param config Robot configuration.
   * @return Validation report.
   */
  public static Report validate(CadRobotConfig config) {
    return validate(config, Limits.defaults());
  }

  /**
   * Validates a robot configuration, including its manifest when one is attached. Pose suppliers are
   * not called and mesh files are not read.
   *
   * @param config Robot configuration.
   * @param limits Plausibility limits.
   * @return Validation report.
   */
  public static Report validate(CadRobotConfig config, Limits limits) {
    Objects.requireNonNull(config, "config");
    Objects.requireNonNull(limits, "limits");
    Context ctx = new Context(limits);
    config.getManifest().ifPresent(ctx::checkManifest);

    config.getChassisAsset().ifPresent(a -> ctx.checkAsset("Chassis", a));
    // "Chassis" and "ExtensionEnvelope" are reserved names in collision reports.
    Map<String, String> componentIds = new LinkedHashMap<>();
    ctx.checkId(componentIds, "component", "Chassis");
    ctx.checkId(componentIds, "component", "ExtensionEnvelope");
    for (CadComponentConfig component : config.getAllArticulatedComponents()) {
      ctx.checkId(componentIds, "component", component.getName());
      ctx.checkAsset(component.getName(), component.getAssetConfig());
    }

    Set<String> rollerNames = new LinkedHashSet<>();
    for (CadRollerTelemetryConfig roller : config.getRollerTelemetries()) {
      if (!rollerNames.add(roller.name())) {
        ctx.add(
            Code.DUPLICATE_ID,
            roller.name(),
            "Duplicate roller telemetry name '" + roller.name() + "'.");
      }
    }

    config.getExtensionXyMarginMeters().ifPresent(ctx::checkMargin);
    config
        .getExtensionMaxHeightMeters()
        .ifPresent(h -> ctx.checkDimension("extensionMaxHeightMeters", h));
    config.getExtensionEnvelope().ifPresent(ctx::checkEnvelope);
    return ctx.finish();
  }

  /**
   * Validates a manifest with {@link Limits#defaults()}.
   *
   * @param manifest Robot manifest.
   * @return Validation report.
   */
  public static Report validate(CadRobotManifest manifest) {
    return validate(manifest, Limits.defaults());
  }

  /**
   * Validates link mass properties, joint inertia, extension limits, and link and joint names.
   *
   * @param manifest Robot manifest.
   * @param limits Plausibility limits.
   * @return Validation report.
   */
  public static Report validate(CadRobotManifest manifest, Limits limits) {
    Objects.requireNonNull(manifest, "manifest");
    Objects.requireNonNull(limits, "limits");
    Context ctx = new Context(limits);
    ctx.checkManifest(manifest);
    manifest.extensionXyMarginMeters().ifPresent(ctx::checkMargin);
    manifest
        .extensionMaxHeightMeters()
        .ifPresent(h -> ctx.checkDimension("extensionMaxHeightMeters", h));
    return ctx.finish();
  }

  /**
   * Validates frame and bumper footprint dimensions with {@link Limits#defaults()}. Each value must
   * be finite, positive, and within bounds, and the bumpers must be larger than the frame in both
   * directions.
   *
   * @param frameLengthMeters Frame length along robot X in meters.
   * @param frameWidthMeters Frame width along robot Y in meters.
   * @param bumperLengthMeters Outer bumper length along robot X in meters.
   * @param bumperWidthMeters Outer bumper width along robot Y in meters.
   * @return Validation report.
   */
  public static Report validateDimensions(
      double frameLengthMeters,
      double frameWidthMeters,
      double bumperLengthMeters,
      double bumperWidthMeters) {
    Context ctx = new Context(Limits.defaults());
    ctx.checkDimension("frameLengthMeters", frameLengthMeters);
    ctx.checkDimension("frameWidthMeters", frameWidthMeters);
    ctx.checkDimension("bumperLengthMeters", bumperLengthMeters);
    ctx.checkDimension("bumperWidthMeters", bumperWidthMeters);
    ctx.checkEncloses("bumperLengthMeters", bumperLengthMeters, frameLengthMeters);
    ctx.checkEncloses("bumperWidthMeters", bumperWidthMeters, frameWidthMeters);
    return ctx.finish();
  }

  private static boolean isPositive(double value) {
    return Double.isFinite(value) && value > 0.0;
  }

  /** Mutable state of a single validation pass. */
  private static final class Context {
    private final Limits limits;
    private final Set<Issue> issues = new LinkedHashSet<>();
    // Mass properties already counted from the manifest, which the config's assets share.
    private final Set<CadMassProperties> manifestMass =
        Collections.newSetFromMap(new IdentityHashMap<>());
    private double totalMassKg = 0.0;

    Context(Limits limits) {
      this.limits = limits;
    }

    void add(Code code, String subject, String message) {
      issues.add(new Issue(code, subject, message));
    }

    Report finish() {
      if (totalMassKg > limits.maxMassKg()) {
        add(
            Code.INVALID_MASS,
            "robot",
            "Total mass " + totalMassKg + " kg exceeds " + limits.maxMassKg() + " kg.");
      }
      return new Report(new ArrayList<>(issues));
    }

    void checkManifest(CadRobotManifest manifest) {
      Map<String, String> linkIds = new LinkedHashMap<>();
      List<CadLinkManifest> links = new ArrayList<>();
      manifest.chassis().ifPresent(links::add);
      links.addAll(manifest.links());
      for (CadLinkManifest link : links) {
        checkId(linkIds, "link", link.name());
        link.massProperties()
            .ifPresent(
                props -> {
                  manifestMass.add(props);
                  checkMass(link.name(), props.massKilograms());
                  checkInertia(link.name(), props);
                  addToTotal(props.massKilograms());
                });
      }

      Map<String, String> jointIds = new LinkedHashMap<>();
      for (CadJointManifest joint : manifest.joints()) {
        checkId(jointIds, "joint", joint.name());
        joint.momentOfInertiaKgM2().ifPresent(moi -> checkMoi(joint.name(), "inertia", moi));
      }
    }

    void checkAsset(String name, CadAssetConfig asset) {
      CadMassProperties props = asset.getMassPropertiesOverride().orElse(null);
      boolean fromManifest = props != null && manifestMass.contains(props);
      if (props != null && !fromManifest) {
        checkMass(name, props.massKilograms());
        checkInertia(name, props);
      }
      if (asset.getMassOverrideKg().isPresent()) {
        double massKg = asset.getMassOverrideKg().getAsDouble();
        checkMass(name, massKg);
        if (!fromManifest) {
          addToTotal(massKg);
        }
      } else if (props != null && !fromManifest) {
        addToTotal(props.massKilograms());
      }
    }

    /** Names are compared the same forgiving way CAD lookups compare them. */
    void checkId(Map<String, String> seen, String kind, String name) {
      String previous = seen.putIfAbsent(CadRobotManifest.normalizeName(name), name);
      if (previous != null) {
        add(
            Code.DUPLICATE_ID,
            name,
            "Duplicate " + kind + " ID: '" + name + "' collides with '" + previous + "'.");
      }
    }

    private void addToTotal(double massKg) {
      if (isPositive(massKg)) {
        totalMassKg += massKg;
      }
    }

    private void checkMass(String name, double massKg) {
      if (!isPositive(massKg) || massKg > limits.maxMassKg()) {
        add(
            Code.INVALID_MASS,
            name,
            "Mass of '" + name + "' must be in (0, " + limits.maxMassKg() + "] kg: " + massKg);
      }
    }

    private void checkInertia(String name, CadMassProperties props) {
      checkMoi(name, "Ixx", props.ixxKgM2());
      checkMoi(name, "Iyy", props.iyyKgM2());
      checkMoi(name, "Izz", props.izzKgM2());
    }

    private void checkMoi(String name, String axis, double moi) {
      if (!isPositive(moi) || moi > limits.maxMoiKgM2()) {
        add(
            Code.INVALID_MOI,
            name,
            axis + " of '" + name + "' must be in (0, " + limits.maxMoiKgM2() + "] kg*m^2: " + moi);
      }
    }

    void checkDimension(String name, double meters) {
      if (!isPositive(meters) || meters > limits.maxDimensionMeters()) {
        add(
            Code.INVALID_DIMENSION,
            name,
            name + " must be in (0, " + limits.maxDimensionMeters() + "] m: " + meters);
      }
    }

    /** Unlike other dimensions, a zero extension margin is legal. */
    void checkMargin(double meters) {
      if (meters != 0.0) {
        checkDimension("extensionXyMarginMeters", meters);
      }
    }

    void checkEncloses(String name, double bumperMeters, double frameMeters) {
      if (bumperMeters <= frameMeters) {
        add(
            Code.INVALID_DIMENSION,
            name,
            name + " (" + bumperMeters + " m) must exceed the frame (" + frameMeters + " m).");
      }
    }

    void checkEnvelope(BoundingBox3d box) {
      if (!isPositive(box.sizeX()) || !isPositive(box.sizeY()) || !isPositive(box.sizeZ())) {
        add(
            Code.INVALID_DIMENSION,
            "extensionEnvelope",
            "extensionEnvelope must have a finite, positive size on every axis: " + box);
      }
    }
  }
}
