// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.model;

import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import yacsim.core.manifest.CadJointManifest;
import yacsim.core.manifest.CadJointType;
import yacsim.core.manifest.CadRobotManifest;

/**
 * Prunes self-collision checks for the spinning rollers and flywheels of a manifest-loaded {@link
 * CadRobotConfig}, which otherwise report constant overlaps with the side plates, arms and chassis
 * that hold them.
 *
 * <p>A link is a roller when the joint that drives it is {@link CadJointType#CONTINUOUS} and declares
 * a {@code wheelRadiusMeters}. The rule uses only the manifest, not the live speed or the mesh shape,
 * so continuous joints without a radius (such as a turret) keep all of their checks.
 *
 * <p>Pruning registers ignored collision pairs between each roller and every other part, including
 * {@code "Chassis"}. It does not remove or change any mesh, asset or component, and checks between
 * structural parts are unchanged. A roller is still checked against the {@code ExtensionEnvelope}
 * while its collision checking is enabled. As a consequence, a roller that really strikes a bumper
 * or an arm is no longer reported; only the structure that carries it is.
 */
public final class RollerCollisionPolicy {
  private static final String CHASSIS = "Chassis";

  private RollerCollisionPolicy() {}

  /**
   * Returns whether a joint drives a spinning roller or flywheel.
   *
   * @param joint Manifest joint.
   * @return {@code true} for a continuous joint with a wheel radius.
   */
  public static boolean isContinuousRoller(CadJointManifest joint) {
    Objects.requireNonNull(joint, "joint");
    return joint.type() == CadJointType.CONTINUOUS && joint.wheelRadiusMeters().isPresent();
  }

  /**
   * Ignores self-collision pairs for every roller component in {@code config}. Call this after all
   * components are added and before creating the {@link CadRobotSimulator}. Components added later
   * are not covered until this is called again.
   *
   * @param config Configuration loaded from a manifest or URDF.
   * @return Names of the roller components that were pruned, in component order.
   * @throws IllegalArgumentException If {@code config} has no manifest to classify joints with.
   */
  public static Set<String> apply(CadRobotConfig config) {
    Objects.requireNonNull(config, "config");
    CadRobotManifest manifest =
        config
            .getManifest()
            .orElseThrow(
                () ->
                    new IllegalArgumentException(
                        "RollerCollisionPolicy needs a config loaded from a manifest or URDF."));

    Set<String> rollerLinks = new LinkedHashSet<>();
    for (CadJointManifest joint : manifest.joints()) {
      if (isContinuousRoller(joint)) {
        rollerLinks.add(CadRobotManifest.normalizeName(joint.childLink()));
      }
    }

    List<CadComponentConfig> components = config.getAllArticulatedComponents();
    Set<String> pruned = new LinkedHashSet<>();
    for (CadComponentConfig roller : components) {
      String name = roller.getName();
      if (!rollerLinks.contains(CadRobotManifest.normalizeName(name))) {
        continue;
      }
      config.ignoreCollisionPair(name, CHASSIS);
      for (CadComponentConfig other : components) {
        if (!other.getName().equals(name)) {
          config.ignoreCollisionPair(name, other.getName());
        }
      }
      pruned.add(name);
    }
    return Collections.unmodifiableSet(pruned);
  }
}
