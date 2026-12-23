# GEARS robot with REV motors

A port of the 2026 code of FRC Team 2181 GEARS ([original code](https://github.com/FRCteam2181/2026-Comp-Code)). It uses Commands v3, REVLib 2027, YAMS and YACS.

The 3D models are simple placeholders, so the example runs right away. They are not the real robot.

## Mechanisms

- **Intake arm**: SPARK MAX 14 and 13, two NEO motors.
- **Turret**: SPARK Flex 16, one NEO Vortex, 40:1.
- **Climber**: SPARK MAX 18, one NEO, 25:1.
- **Shooter**: SPARK MAX 9 and 10, two NEO motors. It rides on the turret.
- **Spindexer**: SPARK MAX 11, one NEO, 9:1.
- **Top intake**: SPARK Flex 12, one NEO, 5:1. It rides on the intake arm.
- **Input**: SPARK Flex 15, one NEO, 1:1.

The numbers after the controller are CAN IDs.

## Run it

In PowerShell, from the main folder of the repository:

```powershell
cd examples\commands3\gears_2181_2027
.\setup_gears_2181.ps1
.\gradlew run --refresh-dependencies "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2027_alpha7\jdk"
```

Build the library first, as described in [the list of examples](../../README.md#before-the-first-run).

## Use the real CAD model

Export the Onshape assembly into the same folder. If the joints have the same names, the Java code stays as it is:

```powershell
python ..\..\..\tools\onshape-exporter\yacsim_onshape_exporter.py `
  --url "<link to the Onshape assembly>" `
  --robot-name GEARS_2181 `
  --out src\main\deploy\yacsim\gears2181
```

[How do I export my robot from Onshape?](../../../docs/documentation/how-to/export-onshape-and-cameras.md) explains the keys you need and how to name the joints.
