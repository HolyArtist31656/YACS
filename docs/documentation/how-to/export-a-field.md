---
description: Describe the field once, and create the files for YACS, PathPlanner, YAECE and YAPS.
icon: map
---

# How do I build a field from CAD?

A script turns one description of the field into files for several tools. The ball simulation, the path planner and the strategy code then use the same obstacles.

{% stepper %}
{% step %}
### Describe the field

Create `field_spec.json`. Every part is a box with its smallest and largest corner in meters. Read the corners from the field CAD.

Measure from the blue corner: X points from the blue wall to the red wall. If you measure from the center of the field with X toward the blue wall, add `"fieldOrigin": "CENTER_RED"` next to `seasonName`.

```json
{
  "seasonName": "REBUILT_2026",
  "parts": [
    {
      "name": "OBSTACLE_blue_hub_base",
      "minMeters": [4.0, 3.5, 0.0],
      "maxMeters": [5.2, 4.7, 1.1]
    },
    {
      "name": "SCORING_SITE_blue_hub_opening",
      "minMeters": [4.2, 3.7, 2.0],
      "maxMeters": [5.0, 4.5, 2.4]
    }
  ]
}
```

These numbers are only an example. The start of the name decides what a part is:

* **`OBSTACLE_`**: Robots and balls cannot pass.
* **`SCORING_SITE_`**: Balls score here.
* **`TRENCH_`**: A bar above the floor. Low robots fit under it.
* **`NO_ENTRY_`**: An area that your robot must not enter.

**Check it:** Every part has a name with one of these beginnings.

**If it does not work:** The first corner needs the smaller number for X, Y and Z.
{% endstep %}

{% step %}
### Run the script

Open a terminal in the folder of the [YACS repository](https://github.com/HolyArtist31656/YACS):

```sh
python tools/onshape-field-exporter/field_exporter.py --spec field_spec.json --out field-out
```

* **`--robot-radius 0.45`**: Keeps paths this far away from obstacles, in meters.
* **`--node-size 0.25`**: Size of one cell of the PathPlanner grid, in meters.
* **`--field-type ANDYMARK`**: Field size for `yacsim-field.json`. The default is `WELDED`.
* **`--field-origin BLUE`**: Writes `yacsim-field.json` from the blue corner. The default is `CENTER_RED`, as in WPILib 2027.

**Check it:** The folder `field-out` holds five files:

* **`yacsim-field.json`**: For YACS.
* **`yaps-field.json`**: For [YAPS](https://github.com/Yet-Another-Software-Suite/YAPS).
* **`navgrid.json`**: For PathPlanner.
* **`yaece-season-andymark.json`** and **`yaece-season-welded.json`**: For YAECE, one for each field size.

`yacsim-field.json` starts at the center of the field. The other four files start at the blue corner.

**If it does not work:** Python has to be version 3.10 or newer. Check it with `python --version`.
{% endstep %}

{% step %}
### Load it in YACS

Copy `yacsim-field.json` to `src/main/deploy/yacsim`, and give it to the ball simulation:

```java
ProjectilePhysicsSim sim = new ProjectilePhysicsSim();
sim.addObstacles(FieldObstacle3d.loadFieldManifest(folder.resolve("yacsim-field.json")));
```

The boxes you get are measured from the center of the field, also if the file starts at the blue corner. If your code uses the blue corner, call `loadFieldManifest(file, FieldOrigin.BLUE)`.

**Check it:** A shot into the scoring site increases `sim.getScoredCount()`.

**If it does not work:**

* **Balls pass through everything**: The list is empty. Print its size.
* **Balls miss a goal that they should hit**: The shot and the field use different origins. Robot poses have to start at the center of the field too.
* **Balls bounce off an empty area**: Every part is solid for balls in YACS, also `NO_ENTRY_` areas. Remove those parts from `yacsim-field.json`.
{% endstep %}
{% endstepper %}

{% hint style="warning" %}
`yaps-field.json` always contains the bumps and Hubs of the 2026 field, no matter what your description says. Remove them for another season.
{% endhint %}
