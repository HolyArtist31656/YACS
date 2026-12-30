---
description: Let real YAMS arms, elevators, pivots and swerve drives move the CAD model.
icon: link
---

# How do I connect YAMS mechanisms to my CAD model?

[YAMS](https://yams.yassrobotics.com) simulates your arm, elevator or turret with its real motor and gearing. YACS shows the result on the CAD model. `YacSimYamsFactory` connects the two by joint name.

## Before you start

* You have a YAMS mechanism that works in simulation.
* You have a manifest with a joint for it. See [How do I export my robot from Onshape?](export-onshape-and-cameras.md)

{% stepper %}
{% step %}
### Create the mechanism through the factory

In your mechanism class, replace `new Arm(armConfig, motor)` with `cad.createArm(...)`. The first argument is the name of the joint in the manifest:

```java
public class ArmMechanism implements Mechanism {
  private final Arm arm;

  public ArmMechanism(YacSimYamsFactory cad, ArmConfig armConfig, SmartMotorController motor) {
    arm = cad.createArm("Arm", armConfig, motor);
  }

  /** Call this from Robot.robotPeriodic(). */
  public void periodic() {
    arm.updateTelemetry();
  }

  /** Moves the arm to an angle and ends there. */
  public Command moveTo(Angle angle) {
    return run(coroutine -> {
          coroutine.await(arm.runTo(angle, Degrees.of(2)));
        })
        .named("Move arm to " + angle);
  }
}
```

`createElevator`, `createPivot` and `createFlyWheel` work the same way. On the real robot, the factory returns a normal YAMS mechanism and loads no CAD files.

Remove `arm.simIterate()` from your class. The factory calls it now. If both call it, the arm moves at double speed.

**Check it:** The project builds.

**If it does not work:** `incompatible types` means that the YAMS import is from `yams.commands2`. Use `yams.commands3`.
{% endstep %}

{% step %}
### Load the CAD in Robot.java

Create the factory before the mechanisms, and start the simulator after them:

```java
public class Robot extends TimedRobot {
  private final YacSimYamsFactory cad = loadCad();

  // Create your mechanisms here, and pass "cad" to each of them.

  private static YacSimYamsFactory loadCad() {
    Path folder = Filesystem.getDeployDirectory().toPath().resolve("yacsim");
    try {
      return YacSimYamsFactory.fromManifest(folder.resolve("yacsim-robot.json"));
    } catch (IOException e) {
      throw new UncheckedIOException("Could not load the CAD model", e);
    }
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
  }

  @Override
  public void simulationStart() {
    try {
      cad.startSimulator();
    } catch (IOException e) {
      throw new UncheckedIOException("Could not start the CAD simulation", e);
    }
    cad.printDiagnosticReport();
  }

  @Override
  public void simulationPeriodic() {
    cad.simIterate();
    cad.updateTelemetry();
  }
}
```

For a URDF file, use `YacSimYamsFactory.fromUrdfOrZip(path, options)`.

**Check it:** The report in the console shows `[BOUND]` for each mechanism.

**If it does not work:**

* **`[UNBOUND]`**: The names differ. Print `cad.getUnmatchedMechanisms()` to see which name found no joint. Case, spaces, `_` and `-` do not matter.
* **The part stays in place in AdvantageScope**: Check that `cad.simIterate()` runs, and that the robot is enabled.
{% endstep %}

{% step %}
### Add the swerve drive

Give YACS one mesh for the steering fork and one for the wheel. It draws them at all four modules. Put this at the top of `simulationStart()`, before `cad.startSimulator()`:

```java
Path folder = Filesystem.getDeployDirectory().toPath().resolve("yacsim");
cad.getCadConfig()
    .ifPresent(
        config ->
            YamsCommands3Bridge.attachSwerveModulesWithTruth(
                config,
                drive,
                new CadAssetConfig(folder.resolve("swerve_fork.glb")),
                new CadAssetConfig(folder.resolve("swerve_wheel.glb")),
                0.0508, // wheel radius in meters
                List.of(
                    new Translation3d(0.30, 0.30, 0.0508),
                    new Translation3d(0.30, -0.30, 0.0508),
                    new Translation3d(-0.30, 0.30, 0.0508),
                    new Translation3d(-0.30, -0.30, 0.0508))));
```

`drive` is your YAMS `SwerveDrive`. The module order is front left, front right, back left, back right.

`cad.getCadConfig()` returns an `Optional`, a box that can be empty. It is empty on the real robot, because no CAD is loaded there. `ifPresent` runs your code only when there is a `CadRobotConfig` inside, and calls it `config`.

The swerve call publishes two poses. `RobotPose3d` is where your odometry thinks the robot is. `SimTruthPose3d` is where the simulated robot really is. If you need only the first one, use `attachSwerveModules`.

**Check it:** In AdvantageScope, the wheels turn and steer while you drive.

**If it does not work:** If the wheels are under the floor, the third number of each position is wrong. It is the height of the wheel center.
{% endstep %}
{% endstepper %}

## Parts that move with other parts

The manifest names a parent for every joint. If the parent of `Hood` is `Turret`, the hood turns together with the turret. You do not write any code for that. Create the parent mechanism first.

## Elevators with several stages

One YAMS `Elevator` can move many stages. Get one pose per stage. This also goes into `simulationStart()`, before `cad.startSimulator()`:

```java
cad.getCadConfig()
    .ifPresent(
        config -> {
          List<Supplier<Pose3d>> stages =
              YamsCommands3Bridge.fromYamsCascadeElevator(elevator, 2);
          config.withComponentPoseSupplier("Stage1", stages.get(0));
          config.withComponentPoseSupplier("Carriage", stages.get(1));
        });
```

`elevator` is your YAMS `Elevator`. `Stage1` and `Carriage` are the names of the parts in the manifest.

For an elevator with continuous rigging, use `fromYamsContinuousElevator(elevator, 2, carriageFirst)`.

All methods are in the [reference of `yacsim.commands3`](../../api-reference/packages/yacsim-commands3.md).
