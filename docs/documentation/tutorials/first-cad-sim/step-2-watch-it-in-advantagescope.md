---
description: Move the elevator with a command and see it in 3D.
icon: eye
---

# Watch it move in AdvantageScope

Now you add an elevator to your code, connect it to the CAD model, and look at it in [AdvantageScope](https://docs.advantagescope.org). AdvantageScope shows robot data and comes with WPILib.

{% stepper %}
{% step %}
### Write a pretend elevator

In Commands v3, a class that `implements Mechanism` is one part of the robot that commands can control. This one has no motor. It only remembers its height.

Create `mechanisms/Elevator.java` next to `Robot.java`:

```java
package first.robot.mechanisms;

import static org.wpilib.units.Units.Meters;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.Distance;

/** A pretend elevator without motors. It moves 1 cm per loop. */
public class Elevator implements Mechanism {
  private double heightMeters = 0.0;

  public Distance getHeight() {
    return Meters.of(heightMeters);
  }

  public Command goUpAndDown() {
    return run(coroutine -> {
          double step = 0.01;
          while (true) {
            if (heightMeters >= 0.8) {
              step = -0.01;
            } else if (heightMeters <= 0.0) {
              step = 0.01;
            }
            heightMeters += step;
            coroutine.yield();
          }
        })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Go up and down");
  }
}
```

The part inside `run(...)` is a **coroutine**: code that can pause. `coroutine.yield()` pauses it until the next loop, 20 ms later. So `while (true)` does not block the robot.

**Check it:** Run **WPILib: Build Robot Code**. The build succeeds.

**If it does not work:** `Missing call to coroutine.yield() inside loop` means that the line with `yield()` is outside the loop. Move it in.
{% endstep %}

{% step %}
### Connect it to the CAD model

Replace `Robot.java`:

```java
package first.robot;

import first.robot.mechanisms.Elevator;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Path;
import org.wpilib.command3.Scheduler;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.system.Filesystem;
import yacsim.core.model.CadRobotConfig;
import yacsim.core.model.CadRobotSimulator;
import yacsim.core.yams.MotionAxis;
import yacsim.core.yams.YamsMechanismBridge;

public class Robot extends TimedRobot {
  private final Elevator elevator = new Elevator();
  private CadRobotSimulator cad;

  public Robot() {
    elevator.setDefaultCommand(elevator.goUpAndDown());
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
  }

  /** WPILib calls this once, and only in simulation. */
  @Override
  public void simulationStart() {
    Path folder = Filesystem.getDeployDirectory().toPath().resolve("yacsim");
    try {
      CadRobotConfig config =
          CadRobotConfig.fromManifest(folder.resolve("yacsim-robot.json"))
              .withAutoInstallToAdvantageScope()
              .withComponentPoseSupplier(
                  "Elevator",
                  YamsMechanismBridge.fromDistanceSupplier(
                      elevator::getHeight, new Translation3d(0.0, 0.0, 0.18), MotionAxis.Z));
      cad = new CadRobotSimulator(config);
    } catch (IOException e) {
      throw new UncheckedIOException("Could not load the CAD model", e);
    }
  }

  /** WPILib calls this every 20 ms, and only in simulation. */
  @Override
  public void simulationPeriodic() {
    cad.simIterate();
    cad.updateTelemetry();
  }
}
```

Four parts are new:

* **`withComponentPoseSupplier`** tells YACS where the elevator is. YACS asks for the height again in every loop.
* **`fromDistanceSupplier`** turns a height into a pose. It starts at the joint origin from the manifest and moves along Z.
* **`withAutoInstallToAdvantageScope`** copies the meshes into the asset folder of AdvantageScope.
* **`CadRobotSimulator`** does the work. `simIterate()` updates the robot, and `updateTelemetry()` publishes it.

Run **WPILib: Simulate Robot Code**.

**Check it:** The console shows `Installed AdvantageScope asset bundle` and a folder that ends in `Robot_PracticeBot`.

**If it does not work:** `No component named` means that the name in the code is not in the manifest. The message lists the names you can use.
{% endstep %}

{% step %}
### Open the 3D view

1. Start AdvantageScope. If it was already open, restart it, so that it finds the new robot.
2. Choose **File**, **Connect to Simulator**.
3. Open a **3D Field** tab with **+**.
4. In the list on the left, open `YACSim`. Drag `RobotPose3d` to the list of poses below the field, and choose the robot model `PracticeBot`.
5. Drag `ComponentPoses` onto that robot entry, so that it becomes its component.
6. Set **Coordinate System** to **Center/Red**. WPILib 2027 measures from the center of the field.

**Check it:** A box stands in the middle of the field. The elevator carriage sits on top of it.

**If it does not work:**

* **`PracticeBot` is not in the list of models**: Restart AdvantageScope after the simulation has run once.
* **There is no `YACSim` in the list on the left**: The simulation is not running, or AdvantageScope is not connected to it.
{% endstep %}

{% step %}
### Enable the robot

In the simulation GUI, click **Teleoperated**.

**Check it:** The carriage moves up and down by 0.8 m.

**If it does not work:** Commands stop while the robot is disabled. Check that the GUI still shows **Teleoperated**.
{% endstep %}
{% endstepper %}

You now have CAD, code and a 3D view that belong together. On a real robot, a YAMS elevator replaces the pretend one. [How do I connect YAMS mechanisms to my CAD model?](../../how-to/bridge-yams-2027-mechanisms.md) shows how.

Next you test the robot without looking at it: [Find the tipping point](step-3-find-the-tipping-point.md).
