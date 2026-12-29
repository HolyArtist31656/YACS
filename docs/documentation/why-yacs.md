---
description: What YACS finds before the robot is built, and what it cannot do.
icon: rocket
---

# Why YACS?

Robot code is often finished before the robot. A plain simulation runs that code, but it draws arrows and lines. It also assumes perfect tires, a flat floor and no weight that moves.

YACS uses your CAD files instead.

<figure><img src=".gitbook/assets/yacs-cad-to-sim.svg" alt="Onshape, a URDF export and your robot code feed into YACS. YACS puts the parts together and checks for collisions. It sends the robot to AdvantageScope and to JUnit tests."><figcaption><p>YACS sits between your CAD, your code and your tests.</p></figcaption></figure>

## What it does for you

* **See the real robot**: Every arm, elevator and wheel moves in AdvantageScope as your code tells it to.
* **Find collisions early**: You learn that the intake hits the bumper before you cut metal.
* **Stop typing numbers**: Joint limits and camera positions come from CAD, so they match the robot.
* **Catch paths that tip**: A test fails when a path is too fast for the center of gravity.
* **Plan shots**: See how air drag and spin change the flight of a game piece.
* **Test bad days**: Let sensors drift, wheels slip and robots stop.

## What it does not do

* **It does not run your motors.** YAMS or your own simulation does. YACS shows the result.
* **It does not push things around.** YACS finds a collision, but the robot does not bounce off. For real contact, use [YAPS](https://github.com/Yet-Another-Software-Suite/YAPS).
* **It does not simulate cameras.** [YALL](https://github.com/Yet-Another-Software-Suite) does.
* **It does not replace testing.** The models are simple on purpose. Measure the real robot and correct your numbers.

Convinced? [Install YACS](tutorials/install-yacs.md).
