---
description: Create the manifest and the meshes from your own Onshape assembly.
icon: camera
---

# How do I export my robot from Onshape?

A script in the YACS repository reads your Onshape assembly. It writes `yacsim-robot.json` and one `.glb` mesh for every moving part. It also finds your cameras, so their positions in code match the CAD.

If you do not have API keys for Onshape, export a URDF instead. See [How do I load a URDF export?](load-a-urdf-export.md)

## Before you start

* Install Python 3.10 or newer. The script needs no other packages.
* Download the [YACS repository](https://github.com/HolyArtist31656/YACS) with **Code**, **Download ZIP**.
* Create an API key in your Onshape account. Onshape shows the secret key only once, so save it.

{% hint style="warning" %}
An API key is like a password. Never put it into your robot project or on GitHub.
{% endhint %}

{% stepper %}
{% step %}
### Prepare the assembly

The script reads the top assembly only. It needs this structure:

* **One subassembly per moving part**: Insert the arm as one subassembly, the elevator carriage as another. Each one becomes a mesh.
* **One mate per moving part**: Use a **Revolute**, **Cylindrical** or **Slider** mate in the top assembly. Select the frame first and the moving part second.
* **A clear name for each mate**: It becomes the name of the joint. Call it `Arm`, and not `Revolute 1`.
* **Limits for arms and pivots**: YACS treats a Revolute mate without limits as a spinning wheel.

**Check it:** Drag each mechanism in Onshape. Only that part moves, and it stops at its limits.

**If it does not work:** If you cannot rename the mates, use `--rename Revolute_1=Arm:revolute` in the next steps.
{% endstep %}

{% step %}
### Mark the cameras and the origin

Add a **mate connector** at the lens of each camera. Point its Z axis up and its X axis out of the lens. Start its name with `cam_`, such as `cam_front`. YACS then calls the camera `front`.

Add one more mate connector on the floor in the middle of the robot. Name it `yacsim_origin`. Its X axis points to the front of the robot.

**Check it:** Drag the assembly in Onshape. The mate connectors move together with the robot.

**If it does not work:** A mate connector that stays behind belongs to the wrong part. Create it on the camera or on the frame.
{% endstep %}

{% step %}
### Set your API keys

Open a terminal in the folder of the YACS repository:

{% tabs %}
{% tab title="Windows PowerShell" %}
```powershell
$env:ONSHAPE_ACCESS_KEY = "<your access key>"
$env:ONSHAPE_SECRET_KEY = "<your secret key>"
```
{% endtab %}

{% tab title="macOS or Linux" %}
```sh
export ONSHAPE_ACCESS_KEY="<your access key>"
export ONSHAPE_SECRET_KEY="<your secret key>"
```
{% endtab %}
{% endtabs %}

Then list the mates without exporting anything. Put the address of your assembly between the quotes:

```sh
python tools/onshape-exporter/yacsim_onshape_exporter.py --list-mates --url "<assembly address>"
```

**Check it:** The list shows every mate with its name, part and axis.

**If it does not work:**

* **`Set ONSHAPE_ACCESS_KEY`**: Set both keys again in the same terminal. They are gone when you close it.
* **A mate is missing**: It has another type. Mates inside subassemblies are in the list too.
{% endstep %}

{% step %}
### Export the robot

Write the files straight into your robot project:

```sh
python tools/onshape-exporter/yacsim_onshape_exporter.py --url "<assembly address>" --robot-name MyRobot --out "<your project>/src/main/deploy/yacsim"
```

These options help with large assemblies:

* **`--only-named`**: Skips mates that still have a default name.
* **`--resolution medium`**: Writes finer and larger meshes. The default is `coarse`.
* **`--skip-glb-export`**: Writes only the manifest.

**Check it:** The folder holds `yacsim-robot.json`, `model.glb` and files such as `model_0.glb`.

**If it does not work:** If the robot lies on its side in AdvantageScope, export again with `--gltf-yup`.
{% endstep %}

{% step %}
### Use the camera positions

Read the camera from the manifest instead of typing its position:

```java
CadRobotManifest manifest = CadManifestLoader.loadJson(folder.resolve("yacsim-robot.json"));
Transform3d robotToFrontCamera = manifest.getCameraTransform("front");
```

Give this `Transform3d` to PhotonVision, Limelight or [YALL](https://github.com/Yet-Another-Software-Suite). YACS does not simulate camera images. YALL does.

**Check it:** Print the value. X, Y and Z match the distances you measure in CAD, in meters.

**If it does not work:** If the angles look wrong, check the mate connector. X has to point out of the lens.
{% endstep %}
{% endstepper %}

## What to fix by hand

* **Moving parts in the chassis**: `model.glb` holds the whole assembly, so moving parts appear twice. Export the chassis alone as GLB from Onshape, and replace `model.glb` with it.
* **Parents**: Check `parentLink` of every joint. If the hood sits on the turret but has `Chassis` as its parent, change it to `Turret`.
* **Rollers**: Spinning parts get a simple striped cylinder instead of the CAD mesh. Set its size with `--roller-radius`, in meters.
* **Mass per part**: Each part counts for one link only, so the chassis and the links add up to the whole robot. A link does not include the links it carries. If no part of a link has a material in Onshape, `getLinkMass("Arm")` throws an exception. `getLinkMassOr("Arm", Kilograms.of(3))` returns your own number instead.
* **Field of view**: The script does not know your lens. It uses the values of known camera names, such as `limelight4`, or 70 degrees. Check `fovDegrees` in the manifest.

The [manifest reference](../reference/manifest-and-physics-reference.md) lists every field that you can edit by hand.
