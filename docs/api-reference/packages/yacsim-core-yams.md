---
description: Turn an angle, a distance or a speed into a moving CAD part.
icon: arrows-rotate
---

# yacsim.core.yams

These classes work with any mechanism code, not only YAMS. For YAMS mechanisms, [`YamsCommands3Bridge`](yacsim-commands3.md#yamscommands3bridge) needs less code.

## YamsMechanismBridge

Each method returns a **pose supplier**. That is a function that gives the current position and rotation of a part.

**Arms and elevators**

The angle and distance methods have overloads with `inverted` and `zeroOffset`.

* **`fromAngleSupplier(angleSupplier, pivotMeters, rotationAxis)`**: A part that turns around a point.
* **`fromDistanceSupplier(distanceSupplier, baseMeters, translationAxis)`**: A part that slides.
* **`fromCascadingElevator(totalHeightSupplier, stageCount, baseMeters, translationAxis)`**: One pose supplier per elevator stage.
* **`fromFourBar(armAngleSupplier, pivotMeters, armLengthMeters, rotationAxis)`**: A four-bar arm. Its end stays level.

**Wheels and rollers**

These have an overload with `inverted`.

* **`fromSpinningWheel(wheelAngleSupplier, axleOriginMeters, spinAxis)`**: Uses the angle of the wheel.
* **`fromAngularVelocity(velocitySupplier, axleOriginMeters, spinAxis)`**: Uses the speed of the wheel.
* **`fromMountedRoller(parentPoseSupplier, rollerAngleSupplier, localAxleOffsetMeters, spinAxis)`**: A roller on a moving part.

**Combine poses**

* **`chainParentChild(parentPoseSupplier, childLocalPoseSupplier)`**: A part that rides on another part.
* **`fromPoseSupplier(yamsPoseSupplier, cadMountOffset)`**: Shifts a pose.
* **`fromPoseListSupplier(posesSupplier, stageIndex, cadMountOffset)`**: Takes one pose out of a list.
* **`fromPoseListSuppliers(posesSupplier, stageCount)`**: One pose supplier per item in the list. An overload takes `cadMountOffset`.

**Mass from CAD**

* **`estimateMass(metadata)`**: Mass of a part.
* **`estimateArmMoi(metadata, pivotMeters, rotationAxis)`**: How hard an arm is to turn, as a WPILib `MomentOfInertia`.
* **`estimateArmMoiKgM2(metadata, pivotMeters, rotationAxis)`**: The same as a number.

## MotionAxis

The direction in which a part moves, or the line it turns around.

* **`X`**: Forward.
* **`Y`**: Left. Most arms turn around this axis.
* **`Z`**: Up. Elevators slide along it and turrets turn around it.

**Methods**

* **`toRotation3d(radians)`**: A turn around the axis.
* **`toTranslation3d(meters)`**: A move along the axis.
