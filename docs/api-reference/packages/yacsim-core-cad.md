---
description: Read CAD model files and describe their units and rotation.
icon: cube
---

# yacsim.core.cad

A **mesh** is a 3D shape made of triangles. YACS reads `.glb`, `.gltf`, `.obj` and `.stl` meshes.

* [`CadAssetConfig`](#cadassetconfig): One model file, its units and its mass.
* [`CadCoordinateSystem`](#cadcoordinatesystem): Presets for common CAD programs.
* [`MeshParser`](#meshparser): Reads a model file.
* [`MeshMetadata`](#meshmetadata): What was found in the file.
* [`MeshFormat`](#meshformat): The file types.
* [`GlbMerger`](#glbmerger): Combines `.glb` files.
* [`GlbHeaderValidator`](#glbheadervalidator): Checks a `.glb` file before you load it.
* [`CadMeshValidationException`](#cadmeshvalidationexception): The error for a bad file.

## CadAssetConfig

* **`new CadAssetConfig(meshPath)`**: One model file, in meters.

**Units and rotation**

* **`withCoordinateSystem(preset)`**: Sets units and rotation for your CAD program. Start with this one.
* **`withUnitScaleToMeters(scale)`**: Meters per unit in the file. Default 1.
* **`withMillimeterUnits()`**: The file uses millimeters.
* **`withInchUnits()`**: The file uses inches.
* **`addZeroedRotation(axis, degrees)`**: Adds a turn around `"x"`, `"y"` or `"z"`. Turns happen in the order you add them.
* **`withZeroedRotation(rot)`**: One rotation. Used only if you add no turns.
* **`withZeroedPosition(pos)`**: Shifts the model, in meters.

**Mass**

Without these, YACS estimates the mass from the shape and a density of 2700 kg/m^3 (`DEFAULT_ALUMINUM_DENSITY`).

* **`withMaterialDensity(densityKgPerM3)`**: Another material.
* **`withMassOverrideKg(massKg)`**: The mass you measured.
* **`withMassPropertiesOverride(massProperties)`**: Exact mass, center and inertia from CAD.

**Size limit**

* **`withMaxTriangleBudget(maxTriangles)`**: Default 150,000 (`DEFAULT_MAX_TRIANGLES`). An `.stl` or `.obj` file above it fails to load. A `.glb` file only prints a warning.

**Getters:** `getMeshPath()`, `getUnitScaleToMeters()`, `getDensityKgPerM3()`, `getMassOverrideKg()`, `getMassPropertiesOverride()`, `getZeroedPositionMeters()`, `getZeroedRotation()`, `getOrderedZeroedRotations()`, `getMaxTriangleBudget()`.

### AxisRotation

One turn.

* **`axis`**: `"x"`, `"y"` or `"z"`.
* **`degrees`**: The angle.

## CadCoordinateSystem

* **`WPILIB_NWU`**: Meters, X forward, Y left, Z up. No change needed.
* **`ONSHAPE_GLTF`**: Meters. Turns 90 degrees around X, then 90 around Z.
* **`SOLIDWORKS_MM`**: Millimeters. Same turns as Onshape.
* **`FUSION_360_MM`**: Millimeters. No turn.
* **`BLENDER_GLTF`**: Meters. Turns 90 degrees around X.

**Getters:** `getUnitScaleToMeters()`, `getZeroedRotations()`.

## MeshParser

* **`parse(config)`**: Reads the file of a `CadAssetConfig`. It returns a `MeshMetadata`.
* **`clearCache()`**: Forgets the files it already read. Useful after you export again.
* **`MAX_SUB_OBBS`**: A `.glb` file is split into at most 64 collision boxes.

## MeshMetadata

* **`sourcePath`**: The file.
* **`format`**: The file type.
* **`triangleCount`**: Number of triangles.
* **`fileSizeBytes`**: File size.
* **`localBounds`**: The box around the whole part.
* **`massProperties`**: Mass, center and inertia.
* **`collisionSubBounds`**: The boxes used to check for collisions.

## MeshFormat

The values are `STL`, `OBJ`, `GLB` and `GLTF`.

* **`fromPath(path)`**: Finds the type from the file name.
* **`getExtension()`**: Returns the ending, such as `.glb`.

## GlbMerger

The URDF loader uses this class to join parts into one file.

* **`merge(instances, outputGlb)`**: Writes all models into one `.glb` file.
* **`merge(instances, outputGlb, convertZUpToYUp)`**: Can turn the result, because glTF files use Y for up.
* **`merge(instances, outputGlb, convertZUpToYUp, zShiftMeters)`**: Can also move it up or down.
* **`computeTransformedMinZ(instances)`**: Returns the lowest point, in meters.

### VisualInstance

* **`glbPath`**: The model file.
* **`translationMeters`**, **`rotation`**: Where to put it.
* **`scale`**: Size factor. Normally 1.
* **`noSimplify`**: `true` keeps every triangle in AdvantageScope.

## GlbHeaderValidator

Checks the start of a `.glb` file: the size, the `glTF` mark, version 2, the stated length and the first (JSON) part. It does not read the JSON or anything after it. `MeshParser` and `GlbMerger` do not call it, so call it yourself.

* **`new GlbHeaderValidator()`**: Accepts up to 64 MiB (`DEFAULT_MAX_SIZE_BYTES`).
* **`new GlbHeaderValidator(maxSizeBytes)`**: Your own size limit.
* **`validate(path)`**, **`validate(bytes)`**: Returns a `GlbHeader`, or throws `CadMeshValidationException`.

### GlbHeader

* **`totalLengthBytes`**: Size of the whole file.
* **`jsonChunkLengthBytes`**: Size of the JSON part.

## CadMeshValidationException

Thrown when a model file is damaged or too big. The message says which file.

* **`new CadMeshValidationException(message)`**: Only a message.
* **`new CadMeshValidationException(message, cause)`**: Also keeps the first error.
