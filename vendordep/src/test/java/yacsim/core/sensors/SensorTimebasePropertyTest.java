// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.sensors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.sensors.Lidar3dSim.LidarCluster;
import yacsim.core.sensors.QuestNavSim.VioSample;

/**
 * Checks that sensor times are in seconds and that sensor positions start at the right origin.
 *
 * <p>Truth moves at a known speed, so a wrong latency or timestamp shows up as a wrong position.
 */
class SensorTimebasePropertyTest {
  private static final long SEED = 0x53454E53_2027L;
  private static final int TRIALS = 100;

  private static SensorFaultConfig config(double latencySec, double scanRateHz) {
    return new SensorFaultConfig(1L, latencySec, 0.0, 0.0, scanRateHz, 0.0, 0.45, 20.0, 1.15, 61.0);
  }

  private static Pose3d truthAt(double timeSec, double vx, double vy, double omega) {
    return new Pose3d(
        new Translation3d(3.0 + vx * timeSec, 4.0 + vy * timeSec, 0.1),
        new Rotation3d(0.0, 0.0, omega * timeSec));
  }

  @Test
  void questNavDeliversTheNewestPoseThatIsOneLatencyOld() {
    SplittableRandom random = new SplittableRandom(SEED);
    for (int trial = 0; trial < TRIALS; trial++) {
      double latency = random.nextDouble(0.004, 0.040);
      double vx = random.nextDouble(-4.0, 4.0);
      double vy = random.nextDouble(-4.0, 4.0);
      double omega = random.nextDouble(-0.5, 0.5);
      double start = random.nextDouble(0.0, 100.0);
      QuestNavSim quest = new QuestNavSim(config(latency, 10.0));
      double period = 1.0 / 120.0;
      for (int k = 0; k < 60; k++) {
        double now = start + k * period;
        Optional<VioSample> delivered = quest.step(now, truthAt(k * period, vx, vy, omega));
        String label = "trial " + trial + ", step " + k + ", latency " + latency;
        int age = (int) Math.ceil((latency - 1e-9) / period);
        if (k < age) {
          assertTrue(delivered.isEmpty(), label + ": arrived before the latency was over");
          continue;
        }
        VioSample sample = delivered.orElseThrow();
        double captured = (k - age) * period;
        assertEquals(start + captured, sample.captureTimestampSec(), 1e-9, label);
        Pose3d expected = truthAt(captured, vx, vy, omega);
        assertEquals(expected.getX(), sample.estimatedPose3d().getX(), 1e-9, label);
        assertEquals(expected.getY(), sample.estimatedPose3d().getY(), 1e-9, label);
        assertEquals(expected.getZ(), sample.estimatedPose3d().getZ(), 1e-9, label);
        assertEquals(omega * captured, sample.estimatedPose3d().getRotation().getZ(), 1e-9, label);
      }
    }
  }

  @Test
  void theBuiltInQuestNavLatencyIsSevenToTwelveMilliseconds() {
    assertEquals(7, latencyInMilliseconds(SensorFaultConfig.realistic2027()));
    assertEquals(12, latencyInMilliseconds(SensorFaultConfig.stressFaults()));
  }

  private static int latencyInMilliseconds(SensorFaultConfig config) {
    QuestNavSim quest = new QuestNavSim(config);
    for (int ms = 0; ms < 10_000; ms++) {
      if (quest.step(ms * 1e-3, new Pose3d()).isPresent()) {
        return ms;
      }
    }
    return Integer.MAX_VALUE;
  }

  @Test
  void trackingComesBackWhenTheBlackoutIsOver() {
    SplittableRandom random = new SplittableRandom(SEED + 1);
    for (int trial = 0; trial < TRIALS; trial++) {
      double start = random.nextDouble(0.0, 100.0);
      double duration = random.nextDouble(0.1, 2.0);
      QuestNavSim quest = new QuestNavSim(config(0.0, 10.0));
      quest.injectTrackingLoss(start, duration);
      String label = "trial " + trial + ", blackout " + duration;
      Pose3d truth = new Pose3d();
      assertFalse(quest.step(start, truth).orElseThrow().trackingValid(), label);
      assertFalse(quest.step(start + 0.99 * duration, truth).orElseThrow().trackingValid(), label);
      assertTrue(quest.step(start + 1.01 * duration, truth).orElseThrow().trackingValid(), label);
    }
  }

  @Test
  void lidarScansAtItsRateAndReportsTargetsInTheField() {
    SplittableRandom random = new SplittableRandom(SEED + 2);
    for (int trial = 0; trial < TRIALS; trial++) {
      double rate = random.nextDouble(4.0, 20.0);
      Lidar3dSim lidar = new Lidar3dSim(config(0.0, rate), List.of());
      Pose3d ego =
          new Pose3d(
              new Translation3d(
                  random.nextDouble(6.0, 10.0),
                  random.nextDouble(3.0, 5.0),
                  random.nextDouble(0.0, 0.3)),
              new Rotation3d(0.0, 0.0, random.nextDouble(-Math.PI, Math.PI)));
      double bearing = random.nextDouble(-Math.PI, Math.PI);
      double distance = random.nextDouble(1.0, 5.0);
      Translation3d target =
          new Translation3d(
              ego.getX() + distance * Math.cos(bearing),
              ego.getY() + distance * Math.sin(bearing),
              random.nextDouble(0.0, 1.5));
      // The sensor sits 0.55 m above the robot origin.
      double range = Math.hypot(distance, target.getZ() - ego.getZ() - 0.55);

      int scans = 0;
      double lastScan = Double.NaN;
      double start = random.nextDouble(0.0, 100.0);
      for (int k = 0; k < 1000; k++) {
        double now = start + k * 1e-3;
        Optional<List<LidarCluster>> scan = lidar.scan(now, ego, List.of(target));
        if (scan.isEmpty()) {
          continue;
        }
        String label = "trial " + trial + ", rate " + rate + ", scan " + scans;
        if (scans > 0) {
          assertEquals(1.0 / rate, now - lastScan, 1.01e-3, label);
        }
        lastScan = now;
        scans++;
        assertEquals(1, scan.get().size(), label);
        LidarCluster cluster = scan.get().getFirst();
        assertEquals(now, cluster.timestampSec(), 1e-12, label);
        assertEquals(range, cluster.rangeMeters(), 1e-9, label);
        assertEquals(
            0.0, target.getDistance(cluster.fieldCenterMeters()), 1e-9, label + ": wrong place");
      }
      assertTrue(scans >= 4, "trial " + trial + ": only " + scans + " scans in one second");
    }
  }
}
