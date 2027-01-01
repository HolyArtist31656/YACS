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
* [`CadMeshValidationException`](#cadmeshvalidationexception): The error for a bad file.
* [`StepWrapperHierarchyDetector`](#stepwrapperhierarchydetector): Finds signs of a STEP conversion.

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

## StepWrapperHierarchyDetector

A `.glb` file made from a STEP file often has extra levels and names that say nothing. This class looks for them. It does not change the file, and YACS does not run it for you.

* **`inspect(path)`**: Reads a `.glb` or `.gltf` file. It returns a `Report`.
* **`inspectJson(gltfJson)`**: The same, from glTF JSON text.
* **`MIN_WRAPPER_CHAIN_DEPTH`**: 3.

### Report

* **`wrapperChains`**: 3 or more nested nodes with one child each, no content, and no name or a generic name such as `Occurrence`, `SOLID` or `Part_1`.
* **`duplicateGenericNames`**: Generic names that two or more nodes share.
* **`emptyLeafNodes`**: Nodes with no children and no content.
* **`hasPathologies()`**: `true` if one of the lists is not empty.
* **`diagnostic()`**: A message that tells you to export GLB directly from Onshape. Empty if nothing was found.

These are signs, not proof. An empty node can also be there on purpose.

## CadMeshValidationException

Thrown when a model file is damaged or too big. The message says which file.

* **`new CadMeshValidationException(message)`**: Only a message.
* **`new CadMeshValidationException(message, cause)`**: Also keeps the first error.
