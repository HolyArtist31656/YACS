# Simulate robot faults and match degradation

Use `SimulatedRobotFaultModel` and `MatchDegradationSimModel` in YACSim to verify that your YAECE fault detectors and online RLS capability trackers respond cleanly when a robot browns out, stalls, or slows down mid-match.

## Before you start

- YACSim installed in your robot or simulation project on WPILib `2027.0.0-alpha-8` and Java 25.
- Familiarity with running a YACSim desktop simulation loop (see [First CAD simulation](../tutorials/first-cad-sim/README.md)).

{% stepper %}
{% step %}
### Inject a disabled-robot fault

Create a `SimulatedRobotFaultModel` in your simulation harness and trigger a stall or power-loss window on a target robot ID during autonomous or teleop.

**Check it:** In simulation telemetry, the target robot's velocity drops to zero while its chassis stays at the faulted field pose.
{% endstep %}

{% step %}
### Model progressive match degradation

Add `MatchDegradationSimModel` to scale cycle time or shooter accuracy over match elapsed time (for example, simulating battery voltage sag or intake wear late in teleop).

**Check it:** Run `MatchDegradationSimModelTest` (`./gradlew test --tests "*MatchDegradationSimModelTest"`) and confirm all degradation curves stay finite and monotonic within configured bounds.
{% endstep %}

{% step %}
### Verify downstream YAECE response

Feed the simulated robot telemetry into `DisabledRobotDetector` and `OnlineCapabilityTracker` (as wired in `YAECE-RebuiltSim-Example`'s `Alpha8Wave1Coordinator` and `Alpha8Wave2Coordinator`).

**Check it:** Confirm `DisabledRobotObstaclePromoter` promotes the stalled robot into the navigation grid and `OnlineCapabilityTracker` adapts its estimated cycle time within 2 to 3 observed cycles.
{% endstep %}
{% endstepper %}

## If it did not work

- **Fault never triggers:** Verify you pass monotonic match elapsed seconds into the fault model each 20 ms tick.
- **Simulation diverges on desktop:** Confirm all fault scale factors are finite and clamped to `[0.0, 1.0]` before applying them to chassis velocity.
