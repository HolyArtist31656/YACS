# Field exporter

This script turns one description of a field into files for several tools. For a guide with an example, read [How do I build a field from CAD?](../../docs/documentation/how-to/export-a-field.md)

You need Python 3.10 or newer. There is nothing to install with `pip`.

```sh
python3 tools/onshape-field-exporter/field_exporter.py --spec field_spec.json --out field-out
```

It writes five files:

- **`yacsim-field.json`**: For YACS. Load it with `FieldObstacle3d.loadFieldManifest(...)`.
- **`yaps-field.json`**: For YAPS, on the 16.540480 m x 8.069580 m welded field. The Bumps are `HDPE`, which YAPS gives a wheel grip factor of 0.42. If your spec has no obstacle with `tower` in its name, the file gets both Towers. They reach 1.14 m from the wall and are centered on AprilTags 31 (blue, y = 3.746 m) and 15 (red, y = 4.324 m).
- **`navgrid.json`**: For PathPlanner.
- **`yaece-season-andymark.json`** and **`yaece-season-welded.json`**: For YAECE, one for each field size.

**Options**

- **`--robot-radius`**: Distance to keep from obstacles in meters. Default 0.45.
- **`--node-size`**: Size of one PathPlanner cell in meters. Default 0.25.

## Run the tests

```sh
python3 -m unittest discover -s tools/onshape-field-exporter -p "test_*.py"
```
