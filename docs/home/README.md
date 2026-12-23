---
description: See your CAD model move with your robot code, before the robot is built.
icon: house
---

# YACS

**Yet Another CAD Simulator.** See your CAD model move with your robot code, before the robot is built.

YACS is an open-source library for FRC teams that program in Java with WPILib 2027. It loads your robot from Onshape or a URDF file, and shows it in AdvantageScope.

<figure><img src=".gitbook/assets/yacs-cad-to-sim.svg" alt="Onshape, a URDF export and your robot code feed into YACS. YACS puts the parts together and checks for collisions. It sends the robot to AdvantageScope and to JUnit tests."><figcaption><p>What goes into YACS and what comes out.</p></figcaption></figure>

## Why YACS?

* **Your real robot**: The simulation shows your own CAD model, and the arm moves when your code moves it.
* **Collisions**: YACS tells you when an arm hits the chassis or the robot gets too big.
* **Tipping and grip**: Check an autonomous path in a unit test before you drive it.
* **Shots**: Fly a game piece with air drag and spin, and see where it lands.
* **Sensors that make mistakes**: Test your code with drift, noise and lost tracking.

## Start here

* [Install YACS](../documentation/tutorials/install-yacs.md): Add it to a robot project. This is the first tutorial.
* [Documentation](../documentation/README.md): Tutorials, how-to guides and explanations.
* [API reference](../api-reference/README.md): Every class and method.
* [Changelog](../changelog/README.md): What is new.

{% hint style="warning" %}
YACS is an alpha version for WPILib 2027, which is also an alpha version. Names can still change. Try an update at home, not at an event.
{% endhint %}

## Get help or take part

Look in [Troubleshooting](../documentation/tutorials/troubleshooting.md) first. Ask questions and report bugs on [GitHub](https://github.com/HolyArtist31656/YACS/issues). To change YACS itself, read [the contributing guide](https://github.com/HolyArtist31656/YACS/blob/main/CONTRIBUTING.md).

YACS works with the mechanism library YAMS from [Yet Another Software Suite](https://github.com/Yet-Another-Software-Suite). Its license is LGPL-3.0-or-later.
