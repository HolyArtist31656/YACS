# Darwin with values from CAD

This example shows how much of a robot project can come from CAD. It uses *Darwin*, the 2026 robot of FRC Team 6328 Mechanical Advantage.

The team published its [Onshape assembly](https://cad.onshape.com/documents/2da573df9d139d7a1e0f08a8/w/5266e52966df9f56fcb472f0/e/15a6a42133f059b818ad5264) and its [code](https://github.com/Mechanical-Advantage/RobotCode2026Public) under the MIT license. This example is a community project. Team 6328 did not make or test it.

## What comes from where

**From CAD**, in `src/main/deploy/yacsim/darwin/yacsim-robot.json`:

- The 3D models and where they go.
- Mass and inertia of each part.
- Position, direction and limits of each joint.
- Arm length, drum radius and the radius of each roller.
- The camera and the largest allowed robot size.

**From Java**:

- CAN IDs 11 to 18.
- Motor types and gear ratios.
- Current limits and tuning values.

## Run it

Build the library first, then download the 3D models. The commands are for PowerShell, starting in this folder:

```powershell
cd ..\..\..\vendordep
.\gradlew publish generateVendordepJson "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2027_alpha7\jdk"

cd ..\examples\commands3\darwin_6328_manifest_2027
.\setup_darwin_manifest_cad.ps1
.\gradlew run --refresh-dependencies "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2027_alpha7\jdk"
```

The program creates two things in the folder `advantagescope-assets`:

- **`Robot_DarwinManifest`**: The robot model.
- **`darwin-manifest-layout.json`**: A layout for AdvantageScope.

## See it in AdvantageScope

1. Copy the folder `Robot_DarwinManifest` into the assets folder of AdvantageScope. **Help**, then **Show Assets Folder** opens it.
2. Open `darwin-manifest-layout.json` in AdvantageScope.
3. Click **Teleoperated** in the simulation window.

Four mechanisms and five rollers move. The rollers have colored stripes, so you can see them turn:

- **`model_4.glb`**: Flywheel.
- **`model_5.glb`** and **`model_6.glb`**: Front and back kicker.
- **`model_7.glb`**: Hopper roller.
- **`model_8.glb`**: Intake roller. It rides on the moving `Slamtake` arm.

The striped models come from the [Onshape exporter](../../../tools/onshape-exporter/README.md) with `--augment-rollers`.
