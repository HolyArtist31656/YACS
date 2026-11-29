# `yacsim.core.cad`

Public API types in `yacsim.core.cad` (7 types).

## `CadAssetConfig` (`class`)

Configuration for a single CAD mesh asset (`.glb`, `.gltf`, `.obj`, or `.stl`), including unit scaling, material density, AdvantageScope zeroed transforms, and triangle budget limits.

**Key constructors and methods:**

- `CadAssetConfig(Path meshPath)`
- `CadAssetConfig withUnitScaleToMeters(double scale)`
- `CadAssetConfig withMillimeterUnits()`
- `CadAssetConfig withInchUnits()`
- `CadAssetConfig withMaterialDensity(double densityKgPerM3)`
- `CadAssetConfig withMassOverrideKg(double massKg)`
- `CadAssetConfig withMassPropertiesOverride(CadMassProperties massProperties)`
- `CadAssetConfig withZeroedPosition(Translation3d pos)`
- `CadAssetConfig withZeroedRotation(Rotation3d rot)`
- `CadAssetConfig addZeroedRotation(String axis, double degrees)`
- `CadAssetConfig withCoordinateSystem(CadCoordinateSystem preset)`
- `CadAssetConfig withMaxTriangleBudget(int maxTriangles)`
- `Path getMeshPath()`
- `double getUnitScaleToMeters()`
- `double getDensityKgPerM3()`
- `OptionalDouble getMassOverrideKg()`
- `Optional<CadMassProperties> getMassPropertiesOverride()`
- `Translation3d getZeroedPositionMeters()`

## `CadCoordinateSystem` (`enum`)

Standard CAD export coordinate-system presets that configure unit scaling and ordered AdvantageScope zeroed rotations to align CAD axes with WPILib's NWU frame (+X forward, +Y left, +Z up, meters).

**Key constructors and methods:**

- `double getUnitScaleToMeters()`
- `List<CadAssetConfig.AxisRotation> getZeroedRotations()`

## `CadMeshValidationException` (`class`)

Thrown when a CAD mesh file is missing, unsupported, malformed, or exceeds CPU-parsed triangle budget limits.

**Key constructors and methods:**

- `CadMeshValidationException(String message)`
- `CadMeshValidationException(String message, Throwable cause)`

## `GlbMerger` (`class`)

Zero-dependency pure-Java GLB 2.0 merger for combining multi-`<visual>` URDF links (such as Onshape's native URDF export, where a single ` ` references multiple part `.glb` files with individual `<origin xyz="..." rpy="..."/>` transforms) into one...

**Key constructors and methods:**

- `void merge(List<VisualInstance> instances, Path outputGlb)`
- `double computeTransformedMinZ(List<VisualInstance> instances)`
- `void merge( List<VisualInstance> instances, Path outputGlb, boolean convertZUpToYUp)`
- `void merge( List<VisualInstance> instances, Path outputGlb, boolean convertZUpToYUp, double zShiftMeters)`

## `MeshFormat` (`enum`)

Supported CAD mesh file formats parsed by `MeshParser`.

**Key constructors and methods:**

- `String getExtension()`
- `MeshFormat fromPath(Path path)`

## `MeshMetadata` (`record`)

Immutable metadata extracted from a parsed CAD mesh without retaining GPU vertex buffers.

**Key constructors and methods:**

- `MeshMetadata( Path sourcePath, MeshFormat format, int triangleCount, long fileSizeBytes, BoundingBox3d localBounds, CadMassProperties massProperties)`

## `MeshParser` (`class`)

Zero-dependency CAD mesh parser supporting header-only glTF 2.0 (`.glb`/`.gltf`) with full scene-graph node-transform traversal, plus streaming Wavefront `.obj` and ASCII/binary `.stl` files.

**Key constructors and methods:**

- `void clearCache()`
- `MeshMetadata parse(CadAssetConfig config)`
