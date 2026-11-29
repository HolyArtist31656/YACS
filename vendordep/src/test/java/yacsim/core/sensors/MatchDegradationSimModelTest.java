// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.sensors;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class MatchDegradationSimModelTest {

  @Test
  void rampsCycleTimeSmoothlyAfterDegradationStart() {
    MatchDegradationSimModel model = new MatchDegradationSimModel(5.0, 60.0, 1.5, 20.0);
    assertEquals(5.0, model.simulatedCycleTimeSeconds(30.0), 1e-9);
    assertEquals(6.25, model.simulatedCycleTimeSeconds(70.0), 1e-9);
    assertEquals(7.5, model.simulatedCycleTimeSeconds(100.0), 1e-9);
  }
}
