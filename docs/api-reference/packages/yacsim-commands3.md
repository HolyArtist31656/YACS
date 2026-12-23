---
description: Connect YAMS mechanisms and WPILib commands to the CAD model.
icon: link
---

# yacsim.commands3

These classes need WPILib Commands v3 and the YAMS vendordep. To learn how to use them, read [How do I connect YAMS mechanisms to my CAD model?](../../documentation/how-to/bridge-yams-2027-mechanisms.md)

* [`YacSimYamsFactory`](#yacsimyamsfactory): Creates YAMS mechanisms that move the CAD model.
* [`YamsCommands3Bridge`](#yamscommands3bridge): Connects mechanisms you already have.
* [`CadCollisionTriggers`](#cadcollisiontriggers): Runs a command when parts collide.
* [`CadRobotMechanism`](#cadrobotmechanism): Pairs one WPILib `Mechanism` with a simulator.

## YacSimYamsFactory

Creates a YAMS mechanism and connects it to the CAD joint with the same name. On a real robot it skips the CAD files and only creates the mechanism.

**Create the factory**

* **`fromManifest(manifestPath)`**: Reads a `yacsim-robot.json` file.
* **`fromUrdfOrZip(urdfOrZipPath)`**: Reads a URDF file, a folder or a `.zip`. It uses `CadUrdfOptions.recommended()`.
* **`fromUrdfOrZip(urdfOrZipPath, options)`**: The same, with your own `CadUrdfOptions`.
* **`of(cadConfig)`**: Uses a `CadRobotConfig` you already loaded.
* **`of(cadConfig, isSimulationSupplier)`**: The same, but you decide if this is a simulation. Useful in tests.
* **`passthrough()`**: Never loads CAD files. It only creates mechanisms.

**Create mechanisms**

* **`createArm(jointName, config, motor)`**: Creates a YAMS `Arm`.
* **`createElevator(jointName, config, motor)`**: Creates a YAMS `Elevator`.
* **`createPivot(jointName, config, motor)`**: Creates a YAMS `Pivot`.
* **`createFlyWheel(jointName, config, motor)`**: Creates a YAMS `FlyWheel`. Use it for shooters, intakes and rollers.
* **`attachSwerve(drive, steerForkAsset, wheelAsset, wheelRadiusMeters, moduleLocations)`**: Adds turning swerve modules to the model. It returns `drive`.
* **`registerComponent(jointOrLinkName, mechanism, localPoseSupplier, simIterateHook, telemetryHook)`**: Adds your own kind of mechanism.

**Run it**

* **`startSimulator()`**: Starts the simulator after you created every mechanism. It returns an empty `Optional` on a real robot.
* **`startSimulator(enableNetworkTables)`**: The same, with NetworkTables on or off.
* **`simIterate()`**: Steps every mechanism, then the simulator. Call it from `simulationPeriodic()`.
* **`updateTelemetry()`**: Publishes every mechanism and the CAD model.
* **`printDiagnosticReport()`**: Prints which mechanisms found a CAD joint.
* **`withPublishOnRealRobot(enabled)`**: Also moves and publishes the CAD model on a real robot. Off by default. It works only if you created the factory with `of`.
* **`close()`**: Stops the simulator.

**Getters:** `isSimulationActive()`, `getCadConfig()`, `getManifest()`, `getSimulator()`, `getBoundMechanisms()`, `getUnmatchedMechanisms()`.

## YamsCommands3Bridge

Static methods that turn a YAMS mechanism into a pose for the CAD model. A **pose supplier** is a function that returns the part's current position and rotation.

**Bind to a loaded CAD file**

Use these when the CAD file already knows where each joint is.

* **`bindFromManifest(config, jointName, arm)`**: Connects an `Arm` to a joint. Overloads take an `Elevator`, a `Pivot` or a roller's `SmartMotorController`.
* **`bindFromManifest(config, jointName, rollerMotor, parentPoseSupplier)`**: Connects a roller that rides on a moving part.
* **`autoBind(config, mechanisms)`**: Connects a whole map of names and mechanisms. It returns a `BindingReport`.
* **`poseSupplierFromManifest(manifest, jointName, arm)`**: Returns only the pose supplier. Overloads take a `Pivot` or an `Elevator`.
* **`chainFromManifest(config, jointName, localJointPoseSupplier)`**: Adds the motion of every parent joint to a pose supplier.

**Use the position stored in YAMS**

Use these when your YAMS config already has the mechanism's position. Each one has an overload with a `cadMountOffset`, which shifts the CAD part.

* **`fromYamsMechanism(arm)`**: Works with an `Arm`, `Elevator`, `Pivot`, `FlyWheel`, `DifferentialMechanism` or `DoubleJointedArm`. For a `DoubleJointedArm` it returns the lower part.
* **`fromYamsDoubleJointedArmUpper(arm)`**: The upper part of a `DoubleJointedArm`.
* **`fromYamsFlyWheel(flywheel, cadMountOffset)`**: A `FlyWheel` with a shift.
* **`fromYamsCascadeElevator(elevator, stageCount)`**: One pose supplier per stage. In a cascade elevator all stages move together.
* **`fromYamsContinuousElevator(elevator, stageCount, carriageFirst)`**: One pose supplier per stage. In a continuous elevator the stages move one after another.

**Give the position yourself**

The arm, elevator and pivot methods have overloads with `inverted` and `zeroOffset`.

* **`fromYamsArm(arm, pivotMeters, rotationAxis)`**: Turns around a point.
* **`fromYamsPivot(pivot, pivotMeters, rotationAxis)`**: The same for a `Pivot`, such as a turret.
* **`fromYamsElevator(elevator, baseMeters, translationAxis)`**: Slides along an axis.
* **`fromCascadingElevator(elevator, stageCount, baseMeters, translationAxis)`**: One pose supplier per elevator stage.
* **`fromFourBar(arm, pivotMeters, armLengthMeters, rotationAxis)`**: A four-bar arm. Its end stays level.
* **`fromYamsRollerMotor(rollerMotor, axleOriginMeters, spinAxis)`**: A spinning roller or wheel.
* **`fromMountedYamsRoller(parentPoseSupplier, rollerMotor, localAxleOffsetMeters, spinAxis, inverted)`**: A roller on a moving part.

**Swerve**

* **`fromYamsSwerve(drive, chassisAsset, steerForkAsset, wheelAsset, wheelRadiusMeters, moduleLocations)`**: Creates a `CadDrivetrainConfig` from a YAMS `SwerveDrive`.
* **`attachSwerveModules(config, drive, steerForkAsset, wheelAsset, wheelRadiusMeters, moduleLocations)`**: Adds moving modules to a loaded robot.
* **`attachSwerveModulesWithTruth(config, drive, steerForkAsset, wheelAsset, wheelRadiusMeters, moduleLocations)`**: The same. It also publishes the simulation's exact pose as `SimTruthPose3d`.
* **`attachSwerveModules(config, steerForkAsset, wheelAsset, wheelRadiusMeters, moduleLocations, fieldPoseSupplier, gyroRotationSupplier, modulePositionsSupplier)`**: For a swerve drive that is not from YAMS.

## CadCollisionTriggers

Creates WPILib `Trigger` objects from a `CadRobotSimulator`.

* **`onAnyCollision(simulator)`**: Active during any collision, or when the robot is too big.
* **`onCollisionBetween(simulator, componentA, componentB)`**: Active while these two parts collide.
* **`onExtensionViolation(simulator)`**: Active while a part is outside the allowed robot size.

## CadRobotMechanism

Keeps a WPILib `Mechanism` and its `CadRobotSimulator` together.

* **`new CadRobotMechanism(mechanism, config)`**: Creates the simulator from a `CadRobotConfig`.
* **`new CadRobotMechanism(mechanism, simulator)`**: Uses a simulator you already have.
* **`periodic()`**: Publishes the latest poses. Call it from `robotPeriodic()`.
* **`simulationPeriodic()`**: Reads the poses and checks for collisions.
* **`startSimNotifier()`**: Runs `simulationPeriodic()` for you every 20 ms in simulation.
* **`startSimNotifier(periodSeconds)`**: The same with your own period.
* **`close()`**: Stops the background task and the publishers.

**Getters:** `getMechanism()`, `getSimulator()`.
