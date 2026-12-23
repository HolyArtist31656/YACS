# YACS examples

Five complete robot projects for WPILib `2027.0.0-alpha-8` and Commands v3. If you are new to YACS, do the tutorial [Your first CAD simulation](../docs/documentation/tutorials/first-cad-sim/README.md) first.

| Folder in `commands3/` | Shows |
| --- | --- |
| `arm_and_elevator_2027` | Start here |
| `rebuilt_ballistics_3d_2027` | Shooting |
| `darwin_6328_2027` | An AdvantageScope model |
| `darwin_6328_manifest_2027` | Values from CAD |
| `gears_2181_2027` | Motors from REV |

## Before the first run

The examples use the YACS library from this repository. Build it once in PowerShell:

```powershell
cd vendordep
.\gradlew build publish generateVendordepJson "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2027_alpha7\jdk"
```

On macOS or Linux, use `sh ./gradlew` and the Java folder of your WPILib installation. The setup scripts below need PowerShell.

## arm_and_elevator_2027

A swerve robot with an elevator and an arm. The 3D models are included, so you can run it right away:

```powershell
cd examples\commands3\arm_and_elevator_2027
.\gradlew run "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2027_alpha7\jdk"
```

It connects angles and distances to CAD parts, and the arm rides on the moving elevator. It also limits the robot size and adds a camera.

## rebuilt_ballistics_3d_2027

A robot that shoots Fuel on the 2026 field. It draws the arc of each ball and counts scores. It also publishes two poses: the one your odometry believes and the exact one.

```powershell
cd examples\commands3\rebuilt_ballistics_3d_2027
.\setup_rebuilt_3d.ps1
.\gradlew run "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2027_alpha7\jdk"
```

## darwin_6328_2027

*Darwin*, the 2026 robot of FRC Team 6328 Mechanical Advantage. The team published its [code and 3D models](https://github.com/Mechanical-Advantage/RobotCode2026Public) under the MIT license. This example is a community project. Team 6328 did not make or test it.

It loads an existing AdvantageScope robot folder and connects YAMS mechanisms to it. Download the models once, then run it:

```powershell
cd examples\commands3\darwin_6328_2027
.\setup_darwin_cad.ps1
.\gradlew run "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2027_alpha7\jdk"
```

Click **Teleoperated** in the simulation window. In AdvantageScope, connect to `127.0.0.1`.

## darwin_6328_manifest_2027

The same robot, but masses, joints and limits come from `yacsim-robot.json`. The Java code holds only motors, gears and tuning values. Read [the README of this example](commands3/darwin_6328_manifest_2027/README.md).

## gears_2181_2027

A port of the 2026 code of FRC Team 2181 GEARS, with REV motor controllers. It has rollers that ride on a moving arm and a shooter on a turret. Read [the README of this example](commands3/gears_2181_2027/README.md).
