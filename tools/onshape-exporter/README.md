# Onshape robot exporter

This script reads a robot from Onshape and writes the files that YACS loads. For a guide with every step, read [How do I export my robot from Onshape?](../../docs/documentation/how-to/export-onshape-and-cameras.md)

You need Python 3.10 or newer. There is nothing to install with `pip`.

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

## Add striped rollers

This works without Onshape keys. It creates a striped model for every roller in an existing `yacsim-robot.json`, so you can see it turn:

```powershell
python tools/onshape-exporter/yacsim_onshape_exporter.py --augment-rollers src/main/deploy/yacsim/yacsim-robot.json
```

## Run the tests

```sh
python3 -m unittest discover -s tools/onshape-exporter -p "test_*.py"
```
