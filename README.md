<h1 align="center">YACS</h1>

<p align="center"><b>Yet Another CAD Simulator</b><br>
See your CAD model move with your robot code, before the robot is built.</p>

<p align="center">
  <a href="https://github.com/HolyArtist31656/YACS/actions/workflows/ci.yml"><img src="https://github.com/HolyArtist31656/YACS/actions/workflows/ci.yml/badge.svg" alt="CI status"></a>
  <a href="LICENSE.txt"><img src="https://img.shields.io/badge/license-LGPL--3.0--or--later-blue" alt="License: LGPL-3.0-or-later"></a>
</p>

<p align="center">
  <a href="docs/documentation/README.md"><b>Documentation</b></a> |
  <a href="examples/README.md"><b>Examples</b></a> |
  <a href="docs/api-reference/README.md">API reference</a> |
  <a href="docs/changelog/README.md">Changelog</a>
</p>

---

YACS is an open-source library for FRC teams that program in Java with WPILib 2027. It loads your robot from Onshape or a URDF file (a robot description that many CAD programs can export). It moves the model with your own code and shows it in AdvantageScope.

<p align="center">
  <img src="docs/.gitbook/assets/yacs-cad-to-sim.svg" width="800" alt="Onshape, a URDF export and your robot code feed into YACS. YACS puts the parts together and checks for collisions. It sends the robot to AdvantageScope and to JUnit tests.">
</p>

## Why YACS?

- **Your real robot.** The simulation shows your own CAD model. The arm moves when your code moves it.
- **Collisions.** YACS tells you when an arm hits the chassis or the robot gets too big.
- **Tipping and grip.** Check an autonomous path in a unit test before you drive it.
- **Shots.** Fly a game piece with air drag and spin, and see where it lands.
- **Sensors that make mistakes.** Test your code with drift, noise and lost tracking.

To simulate cameras and AprilTags, use YALL. To let robots push each other and push balls, use [YAPS](https://github.com/Yet-Another-Software-Suite/YAPS).

## Get started

1. **Create a WPILib 2027 project** in Java. Use the **Timed Robot** template and check **Enable Desktop Support**.
2. **Install Commands v3.** In VS Code, click the WPILib logo in the left bar and install the WPILib library for Commands v3.
3. **Install YAMS, then YACS.** Run **WPILib: Manage Vendor Libraries**, choose **Install new libraries (online)**, and paste one address at a time:

   ```text
   https://cdn.yassrobotics.com/yams_commands3.json
   https://holyartist31656.github.io/YACS/vendordeps/yacsim_commands3.json
   ```

4. **Correct the YAMS ID.** YACS `2027.6.6-alpha8` and older versions ask for a wrong ID. Open `vendordeps/yacsim_commands3.json` and replace the first ID with the second one:

   ```text
   a1051e86-a979-4880-a28b-a0d5362d1d97
   9eadd383-6bdc-4107-957a-b50cd3146f17
   ```

5. **Follow the first tutorial.** [Your first CAD simulation](docs/documentation/tutorials/first-cad-sim/README.md) shows a robot with a moving elevator in AdvantageScope.

> **Alpha version:** WPILib 2027 is a beta version and YACS is an alpha version. Names can still change. Try an update at home, not at an event.

## What it looks like

This robot loads its CAD model and moves the elevator part with the elevator code:

```java
public class Robot extends TimedRobot {
  private final Elevator elevator = new Elevator(); // your own mechanism class
  private CadRobotSimulator cad;

  @Override
  public void simulationStart() {
    Path file = Filesystem.getDeployDirectory().toPath().resolve("yacsim/yacsim-robot.json");
    try {
      cad =
          new CadRobotSimulator(
              CadRobotConfig.fromManifest(file)
                  .withAutoInstallToAdvantageScope()
                  .withComponentPoseSupplier(
                      "Elevator", // the name of the part in CAD
                      YamsMechanismBridge.fromDistanceSupplier(
                          elevator::getHeight, new Translation3d(0.0, 0.0, 0.18), MotionAxis.Z)));
    } catch (IOException e) {
      throw new UncheckedIOException("Could not load the CAD model", e);
    }
  }

  @Override
  public void simulationPeriodic() {
    cad.simIterate(); // read the poses and check for collisions
    cad.updateTelemetry(); // send them to AdvantageScope
  }
}
```

The complete file, with imports and the `Elevator` class, is in [Watch it in AdvantageScope](docs/documentation/tutorials/first-cad-sim/step-2-watch-it-in-advantagescope.md).

## If it did not work

- **`Conflicting Vendor Dependency`**: The message ends with the library that is missing. If it names YAMS, do step 4 again.
- **`No component named ...`**: The name in your code differs from the name in CAD. The message lists the names that exist.
- **The robot does not move**: Commands run only while the robot is enabled. Click **Teleoperated** in the simulation window.
- **Something else**: Look in [Troubleshooting](docs/documentation/tutorials/troubleshooting.md), or [open an issue](https://github.com/HolyArtist31656/YACS/issues).

## Contributing

[CONTRIBUTING.md](CONTRIBUTING.md) explains how to build and test YACS.

## License

YACS is licensed under the GNU Lesser General Public License, version 3.0 or later. The full text is in [LICENSE.txt](LICENSE.txt).
