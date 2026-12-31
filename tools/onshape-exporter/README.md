# Onshape robot exporter

This script reads a robot from Onshape and writes the files that YACS loads. For a guide with every step, read [How do I export my robot from Onshape?](../../docs/documentation/how-to/export-onshape-and-cameras.md)

You need Python 3.10 or newer. There is nothing to install with `pip`, except for the [collision hulls](#collision-hulls-for-mujoco-prototype).

## Export a robot

Create an API key pair in Onshape, and give it to the script. In PowerShell:

```powershell
$env:ONSHAPE_ACCESS_KEY = "<your access key>"
$env:ONSHAPE_SECRET_KEY = "<your secret key>"

python tools/onshape-exporter/yacsim_onshape_exporter.py `
  --url "<link to the Onshape assembly>" `
  --robot-name MyRobot `
  --out src/main/deploy/yacsim
```

Keep the keys secret. Do not put them in a file that you share or commit.

**Useful options**

- **`--list-mates`**: Only prints the joints it finds.
- **`--rename Revolute_1=Turret:revolute`**: Gives a joint a better name and type.
- **`--only-named`**: Skips joints that still have a default name.
- **`--resolution fine`**: More detail in the models. The default is `coarse`.
- **`--help`**: Lists every option.

### Mates inside subassemblies

The exporter reads mates and camera connectors at every subassembly depth. A joint inside a moving subassembly gets that link as its parent.

If two placements of a subassembly contain the same mate, the names get the subassembly in front, such as `Module_FL_Steer` and `Module_FR_Steer`. `--rename` accepts these names too. `--list-mates` shows which subassembly each mate is in.

### Mass and inertia of each link

The exporter reads the mass of every part from Onshape and adds up the parts of each link. The result is `massProperties` with six signed tensor entries: `ixxKgM2`, `iyyKgM2`, `izzKgM2`, `ixyKgM2`, `ixzKgM2` and `iyzKgM2`.

- The tensor is about the center of mass of the link. Its axes are the robot axes. The center of mass is measured from the joint.
- The off-diagonal entries keep the sign that Onshape returns.
- The export stops with an error if a tensor breaks the triangle inequality or is not positive-definite.
- Each part counts for one link only, and the chassis gets the parts that no joint moves. The chassis and the links add up to the whole robot, as MuJoCo expects.
- A link does not include the links it carries. For the gravity load or the inertia that a motor sees, add the carried links.
- A part joins a moving link through a `FASTENED` mate, a mate group, or the subassembly it is in. A joint that you leave out with `--only-named` or `--prefix` counts as fixed.
- A part without a material in Onshape adds no mass. A link where no part has a material has no `massProperties`.
- The exporter prints a warning if the links differ from the robot mass in Onshape by more than 0.1%.
- Each different part takes one Onshape API request.
- `CadManifestLoader` in Java reads all six entries.

## Add striped rollers

This works without Onshape keys. It creates a striped model for every roller in an existing `yacsim-robot.json`, so you can see it turn:

```powershell
python tools/onshape-exporter/yacsim_onshape_exporter.py --augment-rollers src/main/deploy/yacsim/yacsim-robot.json
```

## Robot MJCF for YAPS

`--emit-mjcf` also writes the robot as one MJCF file, with its joints, masses, motors, and sensors. The other output files stay the same. This needs no extra packages.

```powershell
python tools/onshape-exporter/yacsim_onshape_exporter.py `
  --url "<onshape-assembly-url>" --robot-name MyRobot --out export `
  --emit-mjcf src/main/deploy/robot.xml
```

Load it in YAPS with the root body name `robot`:

```java
RobotModel model =
    RobotModel.fromMjcf(Filesystem.getDeployDirectory().toPath().resolve("robot.xml"), "robot");
```

Add mate connectors to the assembly in Onshape and give them these names. `<name>` is your own label. Attach each connector to the part that it moves with.

| Connector | Where to put it | Result in the MJCF |
| --- | --- | --- |
| `roller_<name>` | Middle of a roller on a revolute mate without limits | Motor (Nm) and a cylinder that touches game pieces |
| `belt_<name>_1`, `belt_<name>_2` | Start and end of the belt surface, with Z pointing out of the belt | Moving surface from `_1` to `_2` |
| `beambreak_<name>` | Emitter, with Z along the beam | Distance sensor up to 0.5 m |
| `colorsensor_<name>` | Lens, with Z pointing out | Distance sensor up to 0.1 m. It does not read colors |
| `canrange_<name>` | Lens, with Z pointing out | Distance sensor up to 3 m |
| `closing_<name>_1`, `closing_<name>_2` | The same pivot, once on each of the two links | Constraint that closes the linkage |
| `piston_<name>` | Part on a slider mate | Motor (N) on that joint |
| `piston_<name>_1`, `piston_<name>_2` | The two mounting points of a cylinder | Motor (N) that pushes the points apart |
| `channel_<name>_1`, `_2`, `_3`... | Points along the path of a game piece | Tendon that marks the path and has no force |
| `cam_<name>`, `swerve_<name>` | Camera or wheel module | Site that marks the position |

- Every other joint gets a motor named `<joint>_motor`. All motors have a gear of 1, as `MechanismMotor` of YAPS needs.
- For a linkage, leave out the mate that closes it and use the `closing_` connectors instead.
- `--belt-speed` and `--belt-width` apply to all belts. The speed is fixed in the file and is 0 by default. Edit `surfacevel` to give one belt its own speed.
- All rollers use the radius from `--roller-radius`.
- A distance sensor reads a negative number if it hits nothing. It ignores the link that it is on.
- `loop_` works like `closing_`, and `tof_` works like `canrange_`.
- The export stops with an error if a moving link has no mass, or if a connector is on the wrong kind of part. Give the parts a material in Onshape.

**Limits**

- Only rollers and belts can touch anything. The chassis has no collision shape, so it passes through walls until you add one. `mjcf_exporter.py` makes hulls for CAD meshes, in the CAD frame.
- YAPS loads the sensors and tendons, but its Java API cannot read them yet.
- `surfacevel` needs MuJoCo 4.1 or newer.

## Collision hulls for MuJoCo (prototype)

MuJoCo collides a mesh as its convex hull, which closes the inside of a hopper, hood, or chute. `mjcf_exporter.py` splits a concave GLB into several convex hulls, so game pieces can pass through.

This part needs extra packages. The main exporter still needs none.

```powershell
pip install "./tools/onshape-exporter[mjcf]"
python tools/onshape-exporter/mjcf_exporter.py --mesh chute.glb --emit-mjcf chute.xml --max-hulls 24
```

- `--max-hulls` caps the hulls of each mesh. The same input, settings, and CoACD version give the same XML.
- The export stops with an error if a hull reaches more than 5 mm into open space. Raise `--max-hulls`, lower `--threshold`, or change the limit with `--max-intrusion`.
- The depth comes from sample points, so test narrow channels with a ball in MuJoCo.
- Hulls thinner than 2 mm are thickened equally on both sides. Change this with `--min-wall`.
- The mesh must be watertight. Export one solid part at a time.
- A convex mesh stays one hull and skips CoACD.
- `--assembly-json` reads a saved Onshape assembly definition. The mate connectors of [the robot MJCF](#robot-mjcf-for-yaps) become MJCF sites.

All bodies are fixed, in the CAD frame of the GLB. The prototype does not write joints, actuators, or loop constraints.

## Run the tests

```sh
python3 -m unittest discover -s tools/onshape-exporter -p "test_*.py"
```

The MJCF tests need pytest and more packages:

```sh
pip install "./tools/onshape-exporter[mjcf,test]"
pytest tools/onshape-exporter
```
