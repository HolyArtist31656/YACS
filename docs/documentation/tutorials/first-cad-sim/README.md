---
description: Turn CAD files into a moving 3D robot, then test whether it tips.
icon: cube
---

# Your first CAD simulation

In this tutorial you load a small practice robot from CAD files. You move its elevator in simulation. Then you test how hard the robot can drive before it tips.

You do not need a robot, a motor or an Onshape account.

<figure><img src="../../.gitbook/assets/yacs-cad-to-sim.svg" alt="Onshape, a URDF export and your robot code feed into YACS. YACS puts the parts together and checks for collisions. It sends the robot to AdvantageScope and to JUnit tests."><figcaption><p>What goes into YACS and what comes out.</p></figcaption></figure>

## The four steps

1. [Load a robot from CAD files](step-1-export-cad-or-urdf.md). You describe two parts and one joint in a small file.
2. [Watch it move in AdvantageScope](step-2-watch-it-in-advantagescope.md). A command moves the elevator up and down.
3. [Find the tipping point](step-3-find-the-tipping-point.md). A test tells you which turns lift the wheels.
4. [Check an autonomous path](step-4-check-an-autonomous-path.md). A test refuses a path that would tip the robot.

## Before you start

* [Install YACS](../install-yacs.md) in a WPILib 2027 project.
* Know how to run a WPILib simulation. If you do not, read [Introduction to Robot Simulation](https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/introduction.html).

## Words you will see

* **Mesh**: The 3D shape of one part, stored in a `.glb` file.
* **Link**: One rigid part of the robot, such as the elevator carriage.
* **Joint**: Where a link moves. A `prismatic` joint slides, and a `revolute` joint turns.
* **Manifest**: The file `yacsim-robot.json`. It lists all links, joints and cameras.
* **Pose**: A position together with a direction. WPILib calls it `Pose3d`.
* **Center of gravity**: The balance point of the whole robot.

If you get stuck, see [Troubleshooting](../troubleshooting.md).
