---
description: Every public class and method, sorted by package.
icon: terminal
---

# API reference

Look up a class or a method here. To learn YACS from the start, read [Install YACS](../documentation/tutorials/install-yacs.md).

These pages describe the newest code. The [changelog](../changelog/README.md) lists what is not in a release yet.

## Start here

* [`yacsim.core.model`](packages/yacsim-core-model.md): Load your robot and run the simulation.
* [`yacsim.commands3`](packages/yacsim-commands3.md): Connect YAMS mechanisms and run commands on a collision.
* [`yacsim.core.yams`](packages/yacsim-core-yams.md): Move CAD parts with your own angles and distances.

## CAD files

* [`yacsim.core.manifest`](packages/yacsim-core-manifest.md): Read robot files from Onshape or a URDF export.
* [`yacsim.core.cad`](packages/yacsim-core-cad.md): Read 3D models and set their units.
* [`yacsim.core.advantagescope`](packages/yacsim-core-advantagescope.md): Show the robot in AdvantageScope.

## Simulation

* [`yacsim.core.drivetrain`](packages/yacsim-core-drivetrain.md): Move the chassis and wheels.
* [`yacsim.core.physics`](packages/yacsim-core-physics.md): Collisions, tipping, grip and balls on the floor.
* [`yacsim.core.ballistics`](packages/yacsim-core-ballistics.md): Balls in flight.
* [`yacsim.core.sensors`](packages/yacsim-core-sensors.md): Sensor errors and robot faults.

## Helpers

* [`yacsim.core.util`](packages/yacsim-core-util.md): The JSON reader inside YACS.

## How to read a page

* A line like **`step(dtSeconds)`** is a method. The words in brackets are the names of its inputs.
* A name without brackets, like **`massKg`**, is a value of a Java `record`. Read it with `spec.massKg()`.
* **Overload** means the same method name with other inputs.
* Names show the unit: `Meters`, `Rad` for radians, `Mps` for meters per second.

The generated [Javadoc](https://holyartist31656.github.io/YACS/javadoc/) shows the exact Java types.
