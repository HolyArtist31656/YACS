// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.cad;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Checks that the same part gives the same robot, whichever unit the CAD program exports. */
class CadUnitScalePropertyTest {
  private static final long SEED = 0x434144_2027L;
  private static final int TRIALS = 25;

  /** Writes a closed box as OBJ. One OBJ unit is {@code metersPerUnit} meters. */
  private static String boxObj(double[] min, double[] max, double metersPerUnit) {
    StringBuilder obj = new StringBuilder();
    for (int corner = 0; corner < 8; corner++) {
      obj.append("v");
      for (int axis = 0; axis < 3; axis++) {
        double meters = (corner >> axis & 1) == 0 ? min[axis] : max[axis];
        obj.append(' ').append(meters / metersPerUnit);
      }
      obj.append('\n');
    }
    return obj.append("f 1 3 4 2\nf 5 6 8 7\nf 1 2 6 5\nf 3 7 8 4\nf 1 5 7 3\nf 2 4 8 6\n")
        .toString();
  }

  @Test
  void aBoxHasTheSameSizeAndMassInEveryUnit(@TempDir Path folder) throws IOException {
    SplittableRandom random = new SplittableRandom(SEED);
    double density = 2700.0;
    for (int trial = 0; trial < TRIALS; trial++) {
      double[] min = new double[3];
      double[] max = new double[3];
      double volume = 1.0;
      for (int axis = 0; axis < 3; axis++) {
        min[axis] = random.nextDouble(-0.5, 0.5);
        max[axis] = min[axis] + random.nextDouble(0.05, 0.8);
        volume *= max[axis] - min[axis];
      }
      Path meters = write(folder, trial + "_m.obj", boxObj(min, max, 1.0));
      Path millimeters = write(folder, trial + "_mm.obj", boxObj(min, max, 1e-3));
      Path inches = write(folder, trial + "_in.obj", boxObj(min, max, 0.0254));
      Map<String, CadAssetConfig> exports =
          Map.of(
              "meters",
              new CadAssetConfig(meters).withCoordinateSystem(CadCoordinateSystem.WPILIB_NWU),
              "Onshape",
              new CadAssetConfig(meters).withCoordinateSystem(CadCoordinateSystem.ONSHAPE_GLTF),
              "Blender",
              new CadAssetConfig(meters).withCoordinateSystem(CadCoordinateSystem.BLENDER_GLTF),
              "SolidWorks",
              new CadAssetConfig(millimeters)
                  .withCoordinateSystem(CadCoordinateSystem.SOLIDWORKS_MM),
              "Fusion",
              new CadAssetConfig(millimeters)
                  .withCoordinateSystem(CadCoordinateSystem.FUSION_360_MM),
              "millimeters",
              new CadAssetConfig(millimeters).withMillimeterUnits(),
              "inches",
              new CadAssetConfig(inches).withInchUnits());
      for (Map.Entry<String, CadAssetConfig> export : exports.entrySet()) {
        String label = "trial " + trial + ", " + export.getKey();
        MeshMetadata mesh = MeshParser.parse(export.getValue().withMaterialDensity(density));
        assertEquals(min[0], mesh.localBounds().minX(), 1e-6, label);
        assertEquals(min[1], mesh.localBounds().minY(), 1e-6, label);
        assertEquals(min[2], mesh.localBounds().minZ(), 1e-6, label);
        assertEquals(max[0], mesh.localBounds().maxX(), 1e-6, label);
        assertEquals(max[1], mesh.localBounds().maxY(), 1e-6, label);
        assertEquals(max[2], mesh.localBounds().maxZ(), 1e-6, label);
        assertEquals(
            density * volume,
            mesh.massProperties().massKilograms(),
            1e-4 * density * volume,
            label);
      }
    }
  }

  private static Path write(Path folder, String name, String content) throws IOException {
    return Files.writeString(folder.resolve(name), content, StandardCharsets.UTF_8);
  }
}
