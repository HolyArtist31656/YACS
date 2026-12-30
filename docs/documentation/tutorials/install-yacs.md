---
description: Add YACS to a WPILib 2027 project.
icon: download
---

# Install YACS

This page starts with nothing and ends with a robot project that builds with YACS.

YACS is a **vendordep**: a library that WPILib downloads for you. It needs two other vendordeps. **Commands v3** is the WPILib library for commands. [YAMS](https://yams.yassrobotics.com) is a library for arms, elevators and other mechanisms.

## Before you start

* Install [WPILib 2027](https://docs.wpilib.org) `2027.1-1.0-beta`. It brings VS Code, Java 25 and AdvantageScope. YACS `2027.6.6-alpha8` and older versions work only with WPILib `2027.0.0-alpha-8`.
* Connect the computer to the internet for the first build.

{% stepper %}
{% step %}
### Create the project

1. In WPILib VS Code, press <kbd>Ctrl+Shift+P</kbd> and run **WPILib: Create a new project**.
2. Select **Template**, then **Java**, then **Timed Robot**.
3. Choose a folder, a project name and your team number.
4. Check **Enable Desktop Support**, so that you can run the simulation.

**Check it:** Run **WPILib: Build Robot Code**. The build ends with `BUILD SUCCESSFUL`.

**If it does not work:** If the build cannot find Java 25, open the project in the VS Code that came with WPILib 2027.
{% endstep %}

{% step %}
### Install Commands v3 and YAMS

1. Click the **WPILib logo** in the left bar. It opens the list of vendor libraries.
2. Find the WPILib library for **Commands v3** and click **Install**.
3. Press <kbd>Ctrl+Shift+P</kbd> and run **WPILib: Manage Vendor Libraries**.
4. Choose **Install new libraries (online)** and paste this address:

```text
https://cdn.yassrobotics.com/yams_commands3.json
```

**Check it:** The folder `vendordeps` holds `CommandsV3.json` and `yams_commands3.json`.

**If it does not work:** `yams_commands2.json` is for the older Commands v2. Delete it, because both cannot be in one project.
{% endstep %}

{% step %}
### Install YACS

Choose **Install new libraries (online)** again and paste:

```text
https://holyartist31656.github.io/YACS/vendordeps/yacsim_commands3.json
```

**Check it:** The folder `vendordeps` also holds `yacsim_commands3.json`.

**If it does not work:** Some school networks block `github.io`. Open the address in a browser to check, or use another network.
{% endstep %}

{% step %}
### Correct the YAMS ID

Every vendordep has an ID. YACS `2027.6.6-alpha8` and older versions ask for a YAMS ID that does not exist, so the build stops.

Open `vendordeps/yacsim_commands3.json`. If you find the first ID, replace it with the second one:

```text
a1051e86-a979-4880-a28b-a0d5362d1d97
9eadd383-6bdc-4107-957a-b50cd3146f17
```

If the first ID is not in the file, your version already has the fix.

**Check it:** Run **WPILib: Build Robot Code**. The build succeeds.

**If it does not work:**

* **`Conflicting Vendor Dependency`**: The message ends with the name of the library that is missing. If it names YAMS, check the ID again.
* **`Could not resolve yacsim:YACSim-core`**: The computer is offline. Build once with internet.
{% endstep %}
{% endstepper %}

Your project is ready. [Your first CAD simulation](first-cad-sim/README.md) puts a robot in it.

## Updates

Run **WPILib: Manage Vendor Libraries** and choose **Check for updates (online)**. The [Changelog](../../changelog/README.md) lists what changed. If an update brings the old ID back, correct it again.
