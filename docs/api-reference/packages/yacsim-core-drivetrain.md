---
description: Show the chassis, swerve modules and wheels in 3D.
icon: gears
---

# yacsim.core.drivetrain

These classes move the chassis and wheels of your CAD model. If you use YAMS, start with [How do I connect YAMS mechanisms to my CAD model?](../../documentation/how-to/bridge-yams-2027-mechanisms.md)

* [`CadDrivetrainConfig`](#caddrivetrainconfig): The chassis and its wheels.
* [`CadSwerveModuleConfig`](#cadswervemoduleconfig): One swerve module.
* [`YamsDrivetrainBridge`](#yamsdrivetrainbridge): Creates all modules at once.

## CadDrivetrainConfig

* **`new CadDrivetrainConfig(chassisAsset)`**: Starts with the chassis model.
* **`withFieldPoseSupplier(s)`**: Where the robot is on the field.
* **`withGyroRotation3dSupplier(s)`**: The gyro rotation, for tilt in 3D.
* **`addSwerveModule(m)`**: Adds one swerve module.
* **`addDifferentialWheel(name, wheelAsset, mount, wheelRadiusMeters, distSupplier)`**: Adds one wheel of a tank drive. The last value is a function that returns the distance driven, in meters.
* **`withChassisCollisionEnabled(e)`**: Checks collisions with the chassis. On by default.
* **`computeRobotPose3d()`**: Combines the field position with the gyro tilt.
* **`toArticulatedComponents()`**: Returns every wheel and module as a CAD part.
* **`getSwerveModule(name)`**: Finds one module.

**Getters:** `getChassisAsset()`, `getFieldPoseSupplier()`, `getGyroRotation3dSupplier()`, `isChassisCollisionEnabled()`, `getSwerveModules()`.

## CadSwerveModuleConfig

The **steer fork** is the part that turns with the wheel.

* **`new CadSwerveModuleConfig(name, mountingLocationMeters)`**: A module and its place on the robot.
* **`withWheelRadiusMeters(r)`**: Wheel radius. Default 0.0508 m, which is a 4 inch wheel.
* **`withSteerForkAsset(a)`**: The model of the steer fork.
* **`withWheelAsset(a)`**: The model of the wheel.
* **`withModulePositionSupplier(s)`**: A function that returns the angle and distance of this module.
* **`computeSteerForkPose3d()`**, **`computeWheelPose3d()`**: Where the parts are now.
* **`toCadComponents()`**: Returns both as CAD parts.

**Getters:** `getName()`, `getMountingLocationMeters()`, `getWheelRadiusMeters()`, `getSteerForkAsset()`, `getWheelAsset()`.

## YamsDrivetrainBridge

* **`fromYamsSwerve(chassisAsset, steerForkAsset, wheelAsset, wheelRadiusMeters, moduleLocations, fieldPoseSupplier, gyroRotation3dSupplier, modulePositionsSupplier)`**: Creates a `CadDrivetrainConfig` with every module. It works with any swerve library, because it takes only suppliers.
