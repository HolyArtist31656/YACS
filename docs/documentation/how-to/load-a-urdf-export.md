---
description: Load a robot from a URDF file or ZIP, and clean it up in code.
icon: file-zipper
---

# How do I load a URDF export?

**URDF** is a file format for robots. Onshape and other CAD programs can export it as a ZIP file with all meshes inside. YACS loads that ZIP without an API key and without a script.

{% stepper %}
{% step %}
### Load the ZIP

Put the file into `src/main/deploy/yacsim`, and load it instead of a manifest:

```java
CadRobotConfig config =
    CadRobotConfig.fromUrdfOrZip(
        folder.resolve("robot-urdf.zip"), CadUrdfOptions.recommended());
YacSimDiagnostic.printReport(config);
```

`recommended()` removes screws, nuts and other small parts. It also turns off collision checks for parts that no code moves.

**Check it:** The console lists your joints. The number after `Components` is much smaller than the number of parts in CAD.

**If it does not work:** If the ZIP is not found, compare its name with the one in the code, letter by letter.
{% endstep %}

{% step %}
### Give the joints good names

CAD programs often call joints `revolute_1`. Map them to the names in your code:

```java
CadUrdfOptions options =
    CadUrdfOptions.recommended()
        .withJointAlias("revolute_1", "Turret")
        .withJointAlias("slider_1", "Elevator");
```

**Check it:** The report now shows `Turret` and `Elevator`.

**If it does not work:** The first name has to be the one from the report. Upper and lower case do not matter.
{% endstep %}

{% step %}
### Keep only what moves

Many exports have dozens of links that never move. Merge them into the chassis:

```java
CadUrdfOptions options =
    CadUrdfOptions.recommended()
        .withJointAlias("revolute_1", "Turret")
        .withJointAlias("slider_1", "Elevator")
        .keepOnlyJoints(List.of("Turret", "Elevator"))
        .bakeUnboundLinksIntoChassis(true);
```

`bakeUnboundLinksIntoChassis` only works together with `keepOnlyJoints`. Without the list, YACS does not know which parts to merge.

**Check it:** `config.getAllArticulatedComponents().size()` returns `2`.

**If it does not work:** If a part of the turret stays behind, attach it with `.attachLinksToJoint("Turret", "side_plate")`. The second text is a piece of the part name.
{% endstep %}
{% endstepper %}

All options are in the [reference of `yacsim.core.manifest`](../../api-reference/packages/yacsim-core-manifest.md).
