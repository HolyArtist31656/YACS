// Copyright (c) 2026 Nathan Moe / Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.datalog.DataLogReader;
import org.wpilib.datalog.DataLogRecord;
import org.wpilib.datalog.DataLogWriter;
import org.wpilib.datalog.DoubleLogEntry;
import yacsim.core.ballistics.AerodynamicCorrectionConfig;
import yacsim.core.ballistics.ProjectileSpec;
import yacsim.core.ballistics.RobustShotSelector;
import yacsim.core.ballistics.RobustShotSelector.EvaluatedShot;
import yacsim.core.ballistics.RobustShotSelector.ShotCandidate;

final class YacsimWpilogReplayGateTest {

  @Test
  void wpilogBinaryReplayVerifiesMicrosecondTimestampsAndZeroDrift(@TempDir Path tempDir)
      throws IOException {
    ProjectileSpec spec = ProjectileSpec.frcFuel2026();
    AerodynamicCorrectionConfig aero = AerodynamicCorrectionConfig.frcFuelHighFidelity();
    List<ShotCandidate> cands =
        List.of(
            new ShotCandidate(11.5, Math.toRadians(48.0), 50.0),
            new ShotCandidate(13.0, Math.toRadians(60.0), 65.0));

    Optional<EvaluatedShot> golden =
        RobustShotSelector.selectMostRobust(
            spec, aero, 0.65, 2.0, 4.2, 0.25, Math.toRadians(1.0), cands);
    assertTrue(golden.isPresent());
    double goldenRange = golden.get().predictedRangeMeters();

    Path logPath = tempDir.resolve("yacsim_ballistics_gate.wpilog");
    try (DataLogWriter writer = new DataLogWriter(logPath.toString())) {
      DoubleLogEntry rangeEntry = new DoubleLogEntry(writer, "yacsim/predictedRangeMeters");
      for (int i = 0; i < 20; i++) {
        rangeEntry.append(goldenRange, (i + 1) * 20_000L);
      }
      writer.flush();
    }

    DataLogReader reader = new DataLogReader(logPath.toString());
    assertTrue(reader.isValid());
    long prevTs = -1L;
    int samples = 0;
    for (DataLogRecord rec : reader) {
      if (rec.isControl()) {
        continue;
      }
      long ts = rec.getTimestamp();
      assertTrue(ts > prevTs);
      assertTrue(ts < 5_000_000L);
      assertEquals(goldenRange, rec.getDouble(), 0.0);
      prevTs = ts;
      samples++;
    }
    assertEquals(20, samples);
  }
}
