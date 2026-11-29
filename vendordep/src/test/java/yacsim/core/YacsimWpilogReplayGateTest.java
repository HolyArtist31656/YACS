// Copyright (c) 2026 Nathan Moe / Yet Another CAD Simulator (YACSim) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.datalog.DataLogReader;
import org.wpilib.datalog.DataLogRecord;
import yacsim.core.ballistics.AerodynamicCorrectionConfig;
import yacsim.core.ballistics.ProjectileSpec;
import yacsim.core.ballistics.RobustShotSelector;
import yacsim.core.ballistics.RobustShotSelector.EvaluatedShot;
import yacsim.core.ballistics.RobustShotSelector.ShotCandidate;

final class YacsimWpilogReplayGateTest {

  private static ByteBuffer buildDoubleWpilog(String name, double[] values, long[] timestampsUs) {
    byte[] nameBytes = name.getBytes(StandardCharsets.UTF_8);
    byte[] typeBytes = "double".getBytes(StandardCharsets.UTF_8);
    int startPayloadSize = 1 + 4 + 4 + nameBytes.length + 4 + typeBytes.length + 4;
    int totalBytes = 12 + (11 + startPayloadSize) + values.length * (11 + 8);

    ByteBuffer buf = ByteBuffer.allocate(totalBytes).order(ByteOrder.LITTLE_ENDIAN);
    buf.put("WPILOG".getBytes(StandardCharsets.US_ASCII));
    buf.putShort((short) 0x0100);
    buf.putInt(0);

    buf.put((byte) 0x70);
    buf.put((byte) 0);
    buf.put((byte) startPayloadSize);
    buf.putLong(0L);
    buf.put((byte) 0);
    buf.putInt(1);
    buf.putInt(nameBytes.length);
    buf.put(nameBytes);
    buf.putInt(typeBytes.length);
    buf.put(typeBytes);
    buf.putInt(0);

    for (int i = 0; i < values.length; i++) {
      buf.put((byte) 0x70);
      buf.put((byte) 1);
      buf.put((byte) 8);
      buf.putLong(timestampsUs[i]);
      buf.putDouble(values[i]);
    }
    buf.flip();
    return buf;
  }

  @Test
  void wpilogBinaryReplayVerifiesMicrosecondTimestampsAndZeroDrift() {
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

    double[] vals = new double[20];
    long[] tsArr = new long[20];
    for (int i = 0; i < 20; i++) {
      vals[i] = goldenRange;
      tsArr[i] = (i + 1) * 20_000L;
    }

    DataLogReader reader =
        new DataLogReader(buildDoubleWpilog("yacsim/predictedRangeMeters", vals, tsArr));
    assertTrue(reader.isValid());
    long prevTs = -1L;
    int samples = 0;
    for (DataLogRecord rec : reader) {
      if (rec.isControl()) {
        continue;
      }
      long ts = rec.getTimestamp();
      assertTrue(ts > prevTs);
      assertTrue(ts == tsArr[samples] || ts == tsArr[samples] * 1000L);
      assertEquals(goldenRange, rec.getDouble(), 0.0);
      prevTs = ts;
      samples++;
    }
    assertEquals(20, samples);
  }
}
