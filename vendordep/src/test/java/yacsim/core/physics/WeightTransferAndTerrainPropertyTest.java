// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.physics.DynamicWeightTransferModel.CornerLoads;
import yacsim.core.physics.TerrainBumpHeightmap.ChassisTerrainSample;

/**
 * Checks the signs of the wheel loads and of the terrain tilt with moment balances.
 *
 * <p>The frame is NWU: +X forward, +Y left, +Z up, positive pitch is nose down and positive roll is
 * right side down.
 */
class WeightTransferAndTerrainPropertyTest {
  private static final long SEED = 0x59414353_2027L;
  private static final int TRIALS = 1000;
  private static final double GRAVITY = 9.80665;

  private static double front(CornerLoads loads) {
    return loads.frontLeftNewtons() + loads.frontRightNewtons();
  }

  private static double left(CornerLoads loads) {
    return loads.frontLeftNewtons() + loads.backLeftNewtons();
  }

  @Test
  void wheelLoadsBalanceTheMomentsAroundBothAxes() {
    SplittableRandom random = new SplittableRandom(SEED);
    int checked = 0;
    for (int i = 0; i < TRIALS; i++) {
      double wheelbase = random.nextDouble(0.45, 0.75);
      double trackwidth = random.nextDouble(0.45, 0.75);
      double mass = random.nextDouble(35.0, 68.0);
      double cgX = random.nextDouble(-0.06, 0.06);
      double cgY = random.nextDouble(-0.06, 0.06);
      double cgZ = random.nextDouble(0.1, 0.35);
      double ax = random.nextDouble(-4.0, 4.0);
      double ay = random.nextDouble(-4.0, 4.0);
      double pitch = random.nextDouble(-0.2, 0.2);
      double roll = random.nextDouble(-0.2, 0.2);
      CornerLoads loads =
          new DynamicWeightTransferModel(wheelbase, trackwidth)
              .compute(mass, new Translation3d(cgX, cgY, cgZ), ax, ay, pitch, roll);
      if (loads.isWheelLifting()) {
        continue;
      }
      checked++;
      String label = "trial " + i;
      double normal = mass * GRAVITY * Math.cos(pitch) * Math.cos(roll);
      assertEquals(normal, loads.totalNormalNewtons(), 1e-6, label);
      assertEquals(
          normal, front(loads) + loads.backLeftNewtons() + loads.backRightNewtons(), 1e-6, label);

      // Around the ground point under the robot center: the weight sits at cgX, and the inertial
      // force pushes backward at height cgZ. Nose down (positive pitch) pulls the weight forward.
      double pitchMoment = normal * cgX - mass * cgZ * (ax - GRAVITY * Math.sin(pitch));
      assertEquals(pitchMoment, (2.0 * front(loads) - normal) * 0.5 * wheelbase, 1e-6, label);

      // The same around X. Right side down (positive roll) pulls the weight to the right.
      double rollMoment = normal * cgY - mass * cgZ * (ay + GRAVITY * Math.sin(roll));
      assertEquals(rollMoment, (2.0 * left(loads) - normal) * 0.5 * trackwidth, 1e-6, label);
    }
    assertTrue(checked > TRIALS / 2, "only " + checked + " trials kept all wheels down");
  }

  @Test
  void swappingLeftAndRightSwapsTheLoads() {
    SplittableRandom random = new SplittableRandom(SEED + 1);
    for (int i = 0; i < TRIALS; i++) {
      DynamicWeightTransferModel model =
          new DynamicWeightTransferModel(
              random.nextDouble(0.45, 0.75), random.nextDouble(0.45, 0.75));
      double cgX = random.nextDouble(-0.2, 0.2);
      double cgY = random.nextDouble(-0.2, 0.2);
      double cgZ = random.nextDouble(0.0, 0.9);
      double ax = random.nextDouble(-10.0, 10.0);
      double ay = random.nextDouble(-10.0, 10.0);
      double pitch = random.nextDouble(-0.4, 0.4);
      double roll = random.nextDouble(-0.4, 0.4);
      CornerLoads loads =
          model.compute(55.0, new Translation3d(cgX, cgY, cgZ), ax, ay, pitch, roll);
      CornerLoads mirrored =
          model.compute(55.0, new Translation3d(cgX, -cgY, cgZ), ax, -ay, pitch, -roll);
      String label = "trial " + i;
      assertEquals(loads.frontLeftNewtons(), mirrored.frontRightNewtons(), 1e-6, label);
      assertEquals(loads.backLeftNewtons(), mirrored.backRightNewtons(), 1e-6, label);
      assertEquals(loads.tipRiskRatio(), mirrored.tipRiskRatio(), 1e-9, label);
      assertTrue(loads.minCornerNewtons() >= 0.0, label);
      assertEquals(
          loads.totalNormalNewtons(),
          front(loads) + loads.backLeftNewtons() + loads.backRightNewtons(),
          1e-6,
          label);
    }
  }

  /** On a ramp that rises along +X, the tilt follows from the heading alone. */
  @Test
  void aRobotOnARampTiltsAwayFromTheHighSideAtEveryHeading() {
    SplittableRandom random = new SplittableRandom(SEED + 2);
    for (int i = 0; i < TRIALS; i++) {
      double rise = random.nextDouble(0.5, 3.0);
      double slope = rise / 10.0;
      TerrainBumpHeightmap terrain =
          new TerrainBumpHeightmap().addRampX("ramp", 0.0, 0.0, 10.0, 8.0, rise);
      double x = random.nextDouble(1.0, 9.0);
      double y = random.nextDouble(1.0, 7.0);
      double heading = random.nextDouble(-Math.PI, Math.PI);
      double wheelbase = random.nextDouble(0.45, 0.75);
      double trackwidth = random.nextDouble(0.45, 0.75);
      ChassisTerrainSample sample =
          terrain.projectPoseToTerrain(
              new Pose2d(x, y, Rotation2d.fromRadians(heading)), wheelbase, trackwidth);
      String label = "trial " + i + ": heading " + heading;

      assertEquals(slope * x, sample.meanHeightMeters(), 1e-9, label);
      assertEquals(slope * x, sample.pose3d().getZ(), 1e-9, label);
      assertEquals(x, sample.pose3d().getX(), 1e-9, label);
      assertEquals(y, sample.pose3d().getY(), 1e-9, label);
      // Facing uphill lifts the nose, which is negative pitch.
      assertEquals(-Math.atan(slope * Math.cos(heading)), sample.pitchRad(), 1e-9, label);
      // Facing +Y puts the high side on the right, which is negative roll.
      assertEquals(-Math.atan(slope * Math.sin(heading)), sample.rollRad(), 1e-9, label);

      CornerLoads loads =
          new DynamicWeightTransferModel(wheelbase, trackwidth)
              .compute(
                  55.0,
                  new Translation3d(0.0, 0.0, 0.2),
                  0.0,
                  0.0,
                  sample.pitchRad(),
                  sample.rollRad());
      double half = 0.5 * loads.totalNormalNewtons();
      if (Math.abs(Math.cos(heading)) > 0.05) {
        assertEquals(-Math.signum(Math.cos(heading)), Math.signum(front(loads) - half), label);
      }
      if (Math.abs(Math.sin(heading)) > 0.05) {
        assertEquals(Math.signum(Math.sin(heading)), Math.signum(left(loads) - half), label);
      }
    }
  }
}
