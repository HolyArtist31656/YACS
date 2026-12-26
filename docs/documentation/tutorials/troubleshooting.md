---
description: What to check when the build fails or the robot looks wrong.
icon: screwdriver-wrench
---

# Troubleshooting

Find what you see, then work down its list. The first check is the most likely cause.

## It does not build

**`Conflicting Vendor Dependency`**

* YACS `2027.6.6-alpha8` and older versions ask for a wrong YAMS ID. [Correct the ID](install-yacs.md#correct-the-yams-id).
* YAMS or Commands v3 is missing. The end of the message names the library.

**A message about `wpilibYear` or `wpilibVersion`**

* WPILib `2027.1-1.0-beta` refuses vendordeps that were made for an alpha version. Update YACS, YAMS and your other vendordeps.

**`package yacsim... does not exist`**

* The vendordep is missing. See [Install YACS](install-yacs.md).

**`cannot find symbol` for a class in these docs**

* The class is newer than your version. The [Changelog](../../changelog/README.md) lists what is not released yet.

**`Missing call to coroutine.yield() inside loop`**

* A loop in a command has to call `coroutine.yield()`. Without it, the whole robot stops.

**`method does not override or implement a method from a supertype`**

* `TimedRobot` has new names since `2027.1-1.0-beta`. `simulationInit()` is now `simulationStart()`, and `teleopExit()` is now `teleopEnd()`. The others changed the same way.

## It crashes when the simulation starts

**`NoSuchMethodError` in a class that starts with `yams`**

* This YAMS version was built for a WPILib alpha version. Install one for the beta.

**`NoSuchFileException`**

* The manifest or a mesh is not in `src/main/deploy/yacsim`. The message ends with the path it looked for.

**`No component named ...`**

* The name in the code is not in the manifest. The message lists all names that exist.

**`CadMeshValidationException`**

* A mesh is damaged, empty or not a `.glb`, `.stl` or `.obj` file. Export it again.

**`IllegalStateException` from `getLinkMass(...)`**

* The manifest has no mass for that part. Use `getLinkMassOr(name, fallback)`.

## The CAD model does not move

* The robot is disabled. Click **Teleoperated** in the simulation GUI.
* `simIterate()` or `updateTelemetry()` does not run. Call both in `simulationPeriodic()`.
* The part is not connected to code. Print the report with `YacSimDiagnostic.printReport(config)` and look for `[UNBOUND]`.
* The command does not run. `Scheduler.getDefault().run()` belongs in `robotPeriodic()`.

## AdvantageScope shows nothing

* It is not connected. Choose **File**, **Connect to Simulator**.
* The robot model is missing. Add `.withAutoInstallToAdvantageScope()`, start the simulation once, and restart AdvantageScope.
* The model has no meshes. AdvantageScope gets only `.glb` files from YACS. Convert `.stl` and `.obj` files first.

## The robot is in the wrong place on the field

* **It is turned by 180 degrees or half a field away**: Set **Coordinate System** in AdvantageScope to **Center/Red**.
* **Robots or balls stick to a wall**: Your positions start at the blue corner, as in 2026. Convert them, or use `FieldOrigin.BLUE`. See [`FieldOrigin`](../../api-reference/packages/yacsim-core-physics.md#fieldorigin).

## A part is in the wrong place

* **Moving parts lie in the corner of the field**: Drag `ComponentPoses` onto the robot entry, and not onto the field.
* **A part is far away from the robot**: Its mesh was exported in millimeters. Set `"unitScaleToMeters": 0.001` for that link. This affects the calculations. For the picture, export the mesh in meters.
* **A part turns around the wrong point**: The origin of the joint in the manifest is wrong. It is the point around which the part turns.
* **A part moves the wrong way**: Add `"inverted": true` to the joint.
* **A part stays behind when its parent moves**: Set the correct `parentLink`.
* **The robot is half under the floor**: Add `.autoGroundChassis()`.

## YACS reports a collision that is not there

* YACS compares boxes, and a box is larger than the part. Add `.ignoreRestingOverlaps()` for parts that touch at the start.
* Ignore one pair with `.ignoreCollisionPair("Arm", "Intake")`.

## A path or a shot gives strange results

* **Everything tips**: The center of gravity is in inches or centimeters. All lengths are in meters.
* **A path fails at sample 1**: The path does not start at speed zero.
* **A shot returns nothing**: The ball never reaches the goal height. Shoot faster or steeper.
* **Angles look random**: Java methods take radians. Use `Math.toRadians(...)`.

## The simulation is slow

* Dozens of small parts cost time. Use `CadUrdfOptions.recommended()` for a URDF.
* Create `CadRobotSimulator` once, and never inside a loop.
* Export meshes with the resolution `coarse`.

Still stuck? Open an issue on [GitHub](https://github.com/HolyArtist31656/YACS/issues) and add the diagnostic report.
