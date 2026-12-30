# Field exporter

This script turns one description of a field into files for several tools. For a guide with an example, read [How do I build a field from CAD?](../../docs/documentation/how-to/export-a-field.md)

You need Python 3.10 or newer. There is nothing to install with `pip`.

```sh
python3 tools/onshape-field-exporter/field_exporter.py --spec field_spec.json --out field-out
```

It writes five files:

- **`yacsim-field.json`**: For YACS. Load it with `FieldObstacle3d.loadFieldManifest(...)`.
- **`yaps-field.json`**: For YAPS.
- **`navgrid.json`**: For PathPlanner.
- **`yaece-season-andymark.json`** and **`yaece-season-welded.json`**: For YAECE, one for each field size.

**Options**

- **`--robot-radius`**: Distance to keep from obstacles in meters. Default 0.45.
- **`--node-size`**: Size of one PathPlanner cell in meters. Default 0.25.
- **`--field-type`**: Field size for `yacsim-field.json`, `WELDED` or `ANDYMARK`. Default `WELDED`.
- **`--field-origin`**: Origin of `yacsim-field.json`, `CENTER_RED` or `BLUE`. Default `CENTER_RED`, the center of the field with X toward the blue wall.

`field_spec.json` is measured from the blue corner. Add `"fieldOrigin": "CENTER_RED"` if yours starts at the center. The files for PathPlanner, YAECE and YAPS always start at the blue corner.

## Run the tests

```sh
python3 -m unittest discover -s tools/onshape-field-exporter -p "test_*.py"
```
