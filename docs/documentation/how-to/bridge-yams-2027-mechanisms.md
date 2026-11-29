# How do I bridge YAMS 2027 mechanisms, nested URDF chains, and dual-pose swerve?

Use this guide to connect YAMS 2027 mechanisms (arms, cascade/continuous elevators, double-jointed arms, turrets, hoods, and swerve drives) into `CadRobotSimulator` with zero manual pose math.

## Before you start

This guide assumes you have a URDF `.zip` or GLB manifest ready (see [Step 1: Export CAD or Load URDF](../tutorials/first-cad-sim/step-1-export-cad-or-urdf.md)).

## Bind YAMS mechanisms and diagnose mismatches

{% stepper %}
{% step %}
### Filter fasteners and bake static plates into `root.glb`

Onshape URDF exports often emit 60+ links for bolts and static plates. Use `CadUrdfOptions.recommended()` with `bakeUnboundLinksIntoChassis(true)` so fasteners are stripped and unbound structural plates stay visually attached to the chassis without bloating AdvantageScope `ComponentPoses`.

```java
// Fragment: load an Onshape URDF zip with fastener filtering and chassis baking
import java.nio.file.Path;
import yacsim.core.manifest.CadManifestLoader;
import yacsim.core.manifest.CadRobotManifest;
import yacsim.core.manifest.CadUrdfOptions;

CadUrdfOptions options =
    CadUrdfOptions.recommended()
        .excludeFasteners(true)
        .disableUnboundCollisions(true)
        .bakeUnboundLinksIntoChassis(true);

CadRobotManifest manifest = CadManifestLoader.loadUrdfZip(Path.of("robot_urdf.zip"), options);
```

**Check it:** Print `manifest.joints().size()` and confirm only your real moving mechanisms remain unbound instead of dozens of bolts and washers.
{% endstep %}

{% step %}
### Run `YacSimDiagnostic` at boot to catch joint name typos

`YacSimDiagnostic.printReport(...)` checks every bound Java mechanism name against your CAD manifest and prints fuzzy token-similarity suggestions whenever a joint alias is misspelled.

```java
// Fragment: validate bindings in robotInit() (package first.robot)
import yacsim.core.manifest.YacSimDiagnostic;

// Pass your CadRobotManifest and CadRobotConfig to YacSimDiagnostic.printReport(...)
```

**Check it:** Confirm `YacSimDiagnostic` reports zero unmatched bindings before launching AdvantageScope.
{% endstep %}

{% step %}
### Wire nested URDF mechanisms and dual-pose swerve (`getSimPose()`)

`YamsCommands3Bridge` automatically chains nested URDF parents (such as a hood mounted on a rotating turret) and supports YAMS 2027's `SwerveDrive.getSimPose()` alongside `drive::getPose` so AdvantageScope can display both `/YACSim/SimTruthPose3d` and noisy fused odometry simultaneously.

```java
// Fragment: use YamsCommands3Bridge for multi-stage YAMS 2027 mechanisms
// - fromYamsCascadeElevator(...)
// - fromYamsContinuousElevator(...)
// - fromYamsMechanism(DoubleJointedArm) / fromYamsDoubleJointedArmUpper(...)
// - attachSwerveModulesWithTruth(...) for dual ground-truth + fused odometry
```

**Check it:** Open AdvantageScope 3D Field and confirm child mechanisms (such as a hood on a turret) rotate cleanly with their parent link rather than snapping to the chassis origin.
{% endstep %}
{% endstepper %}

## If it did not work

- **Child mechanism detaches to `(0, 0, 0)`:** Verify the URDF joint's `parentLink` matches the bound parent component name or alias in `CadRobotConfig`.
- **Spinning rollers trigger false bumper collisions:** Keep `collisionEnabled = false` on `CadJointType.CONTINUOUS` rollers when binding through `YamsCommands3Bridge`.
