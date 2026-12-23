---
description: Find the drag and spin values of your game piece from measured shots.
icon: bullseye
---

# How do I match the ball simulation to real shots?

Old and new game pieces fly differently, and so do balls from two shooters. `BallisticCalibrationFitter` compares measured shots with the simulation. It then finds the drag and spin values that fit best.

## Before you start

You need a working shooter, a tape measure and a phone that records slow motion. Plan for 12 shots or more. Two are the minimum for the code, but too few for a useful result.

{% stepper %}
{% step %}
### Measure the shots

Shoot with different speeds and hood angles. Write down five values for each shot:

* **Speed**: How fast the ball leaves the shooter, in m/s. Measure it in the video, because the wheel is faster than the ball.
* **Hood angle**: The launch angle above the floor.
* **Backspin**: In rad/s. Count the turns of the ball in the video.
* **Distance**: From the shooter to the point where the ball falls to the goal height.
* **Entry angle**: How steeply the ball comes down there.

**Check it:** Your list has short and long shots, and flat and steep ones.

**If it does not work:** If the same shot lands in very different places, fix the shooter first. No simulation can match it.
{% endstep %}

{% step %}
### Fit the values

Write the numbers into a small program or test:

```java
List<CalibrationShot> shots = new ArrayList<>();
// speed, hood angle, backspin, distance, entry angle, weight
shots.add(new CalibrationShot(8.0, Math.toRadians(55.0), 60.0, 4.12, Math.toRadians(43.0), 1.0));
// Add one line for each of your shots.

CalibrationResult result =
    BallisticCalibrationFitter.fit(
        ProjectileSpec.frcFuel2026(),
        AerodynamicCorrectionConfig.disabled(),
        0.65, // height of the shooter in meters
        1.83, // height of the goal in meters
        shots,
        0.25, // keep 25% of the shots for the check
        2027L); // seed, so that every run picks the same shots
```

Use a weight below `1.0` for a shot that you measured badly.

**Check it:** Print `result.fittedSpec()`. The drag coefficient is between about 0.3 and 0.8.

**If it does not work:** `IllegalArgumentException` means that there are fewer than two shots, or that one value makes no sense. Angles are in radians.
{% endstep %}

{% step %}
### Check the result

The fitter hides some shots from itself and predicts them afterwards. This tells you whether the result also works for new shots.

```java
System.out.println("Error on known shots: " + result.trainRangeRmseMeters());
System.out.println("Error on hidden shots: " + result.validationRangeRmseMeters());
```

Both numbers are typical errors in meters.

**Check it:** Both errors are small compared with your goal, such as 0.10 m, and close to each other.

**If it does not work:**

* **The second error is much larger**: You have too few shots, or some were measured badly.
* **The second error is `NaN`**: No shot was hidden. Add more shots.
{% endstep %}

{% step %}
### Use the values

`result.fittedSpec()` is a normal `ProjectileSpec`. Copy its numbers into your robot code, and use them in [your shot simulation](simulate-3d-ballistics-and-tune-drag.md).

**Check it:** Simulate one of your shots. The distance matches the tape measure.

**If it does not work:** Check the height of the shooter. Measure it where the ball leaves the last wheel.
{% endstep %}
{% endstepper %}

Measure again when you change wheels, or when a competition brings new game pieces.
