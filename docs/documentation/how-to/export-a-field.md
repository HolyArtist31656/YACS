---
description: Describe the field once, and create the files for YACS, PathPlanner, YAECE and YAPS.
icon: map
---

# How do I build a field from CAD?

A script turns one description of the field into files for several tools. The ball simulation, the path planner and the strategy code then use the same obstacles.

{% stepper %}
{% step %}
### Describe the field

Create `field_spec.json`. Every part is a box with its smallest and largest corner in meters. Read the corners from the field CAD:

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

**Check it:** The folder `field-out` holds five files:

* **`yacsim-field.json`**: For YACS.
* **`yaps-field.json`**: For [YAPS](https://github.com/Yet-Another-Software-Suite/YAPS).
* **`navgrid.json`**: For PathPlanner.
* **`yaece-season-andymark.json`** and **`yaece-season-welded.json`**: For YAECE, one for each field size.

**If it does not work:** Python has to be version 3.10 or newer. Check it with `python --version`.
{% endstep %}

{% step %}
### Load it in YACS

Copy `yacsim-field.json` to `src/main/deploy/yacsim`, and give it to the ball simulation:

```java
ProjectilePhysicsSim sim = new ProjectilePhysicsSim();
sim.addObstacles(FieldObstacle3d.loadFieldManifest(folder.resolve("yacsim-field.json")));
```

**Check it:** A shot into the scoring site increases `sim.getScoredCount()`.

**If it does not work:**

* **Balls pass through everything**: The list is empty. Print its size.
* **Balls bounce off an empty area**: Every part is solid for balls in YACS, also `NO_ENTRY_` areas. Remove those parts from `yacsim-field.json`.
{% endstep %}
{% endstepper %}

{% hint style="warning" %}
`yaps-field.json` always contains the bumps and Hubs of the 2026 field, no matter what your description says. It also gets the 2026 Towers if no `OBSTACLE_` name contains `tower`. Remove them for another season.
{% endhint %}
