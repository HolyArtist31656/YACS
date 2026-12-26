---
description: Describe a practice robot in a small file and load it.
icon: file-import
---

# Load a robot from CAD files

YACS needs two things: one **mesh** per moving part, and a **manifest** that says how the parts fit together. Here you use ready-made meshes and write the manifest by hand. Later, [an exporter writes it for you](../../how-to/export-onshape-and-cameras.md).

{% stepper %}
{% step %}
### Download two meshes

Create the folder `src/main/deploy/yacsim` in your project. Save both files there:

* [chassis.glb](https://github.com/HolyArtist31656/YACS/raw/main/examples/commands3/arm_and_elevator_2027/src/main/deploy/yacsim/models/chassis.glb): a plain box for the chassis.
* [elevator\_carriage.glb](https://github.com/HolyArtist31656/YACS/raw/main/examples/commands3/arm_and_elevator_2027/src/main/deploy/yacsim/models/elevator_carriage.glb): the part that goes up and down.

**Check it:** Both files are in the folder, and each is about 1.5 KB.

**If it does not work:** If a file ends in `.glb.txt`, your browser renamed it. Remove the `.txt`.
{% endstep %}

{% step %}
### Describe the robot

Create `yacsim-robot.json` in the same folder:

```json
{
  "robotName": "PracticeBot",
  "chassis": { "name": "Chassis", "meshFile": "chassis.glb" },
  "links": [
    { "name": "Elevator", "meshFile": "elevator_carriage.glb" }
  ],
  "joints": [
    {
      "name": "Elevator",
      "type": "prismatic",
      "parentLink": "Chassis",
      "childLink": "Elevator",
      "originMeters": [0.0, 0.0, 0.18],
      "axis": "Z",
      "minLimit": 0.0,
      "maxLimit": 0.8
    }
  ],
  "cameras": [
    {
      "name": "front",
      "position": [0.30, 0.0, 0.25],
      "rpyRadians": [0.0, -0.26, 0.0],
      "fovDegrees": 82.0,
      "resolution": [1280, 800]
    }
  ]
}
```

All lengths are in meters. X points forward, Y points left and Z points up. So this elevator starts 0.18 m above the floor and slides up by 0.8 m.

**Check it:** VS Code marks no errors in the file.

**If it does not work:** A red line usually means a missing or extra comma just before it.
{% endstep %}

{% step %}
### Load it

Replace the content of `Robot.java`:

```java
package first.robot;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Path;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.Filesystem;
import yacsim.core.manifest.YacSimDiagnostic;
import yacsim.core.model.CadRobotConfig;

public class Robot extends TimedRobot {
  /** WPILib calls this once, and only in simulation. */
  @Override
  public void simulationStart() {
    Path folder = Filesystem.getDeployDirectory().toPath().resolve("yacsim");
    try {
      CadRobotConfig config = CadRobotConfig.fromManifest(folder.resolve("yacsim-robot.json"));
      YacSimDiagnostic.printReport(config);
    } catch (IOException e) {
      throw new UncheckedIOException("Could not load the CAD model", e);
    }
  }
}
```

`CadRobotConfig` holds everything YACS knows about your robot. `YacSimDiagnostic` prints it.

Run **WPILib: Simulate Robot Code** and select the simulation GUI.

**Check it:** The console shows this report:

```text
=== YACSim Diagnostic Report: PracticeBot ===
  Chassis:    chassis.glb
  Components: 1 visual (0 bound, 1 collision-enabled)
  Drivetrain: pose-only
  CAD Joints: 1 movable
    [UNBOUND] Elevator (prismatic, axis=Z) : Chassis -> Elevator
```

`[UNBOUND]` is correct for now. It means that no code moves this joint yet. A hint about `CadUrdfOptions` follows. You can ignore it.

**If it does not work:**

* **`Could not load the CAD model`**: The file is not in `src/main/deploy/yacsim`, or its name is different.
* **`package yacsim... does not exist`**: The vendordep is missing. See [Install YACS](../install-yacs.md).
{% endstep %}
{% endstepper %}

The robot is loaded, but you cannot see it yet. That comes in [Watch it move in AdvantageScope](step-2-watch-it-in-advantagescope.md).
