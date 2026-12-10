---
icon: bullseye
---

# PID tuning for aiming and ranging

**Aiming** turns the robot until the target is at the crosshair. **Ranging** drives forward or back until the target is the right distance away. Both use a **PID controller**: code that turns an error (how far off you are) into a motor command. These gains start from Limelight's [Aiming and Ranging](https://docs.limelightvision.io/docs/docs-limelight/tutorials/tutorial-aiming-and-ranging) example; WPILib's PID docs explain the rest.

Once tracking itself is stable (pipeline tuned, [crosshair calibrated](crosshair-calibration.md)), this is the last step: closing the loop between `tx`/`ty` and drivetrain output. This only applies to direct visual servoing off a target's angles and area ([`VisionTarget.yawDegrees()`](https://yall.yassrobotics.com/api-reference/java-reference/yall.results/vision-target) / `pitchDegrees()` / `areaPercent()`, as in [Basic setup](../tutorials/basic-setup.md)); if you're driving off a pose estimate instead, this doesn't apply, so tune the [pose filter](../how-to-guides/how-do-i-tune-the-pose-filter.md) instead.

The gains on this page come from Limelight's documentation, but they work for any camera: YALL's yaw is positive right for every vendor (like Limelight's `tx`), and its pitch is positive up (the negative of Limelight's per-target `ty`).

## Gains to start from

Limelight's own aiming/ranging example uses simple proportional-only control as its starting point, a reasonable baseline before you add integral/derivative terms:

* **`kP_aim`**
  * Starting value: `-0.1`
  * Drives: Turn rate, from yaw (heading error)
* **`kP_distance`**
  * Starting value: `-0.1`
  * Drives: Forward/back speed, from pitch (range error)
* **`minAimCommand`**
  * Starting value: `0.05`
  * Drives: Deadband floor: the minimum command applied once outside the deadband, so small errors don't get commanded a near-zero output that never overcomes static friction

The negative sign matters: a positive yaw (target to the right) should produce a *negative* turn command if your convention is "positive turn = counterclockwise." Get the sign backwards and the loop actively drives away from the target instead of toward it. Check the range sign the same way against your camera's tilt and target height.

## Deadband

Only apply the aim correction once `|yaw| > 1.0` degrees (this exact threshold is a starting point, not a hard rule). Without a deadband, the loop chases sensor noise once it's essentially on-target, and oscillates instead of settling.

For example:

```java
double steer = 0.0;
Optional<VisionTarget> target = camera.getBestTarget();
if (target.isPresent() && Math.abs(target.get().yawDegrees()) > 1.0) {
    steer = kP_aim * target.get().yawDegrees();
}
```

## Order to tune in

{% stepper %}
{% step %}
### Tune aiming alone

Turn ranging off. Raise the aim gain until the robot turns to the target promptly.

**Check it:** the robot settles facing the target without wobbling.
{% endstep %}

{% step %}
### Tune ranging alone

Turn aiming off and do the same for ranging.

**Check it:** the robot settles at the right distance without rocking back and forth.
{% endstep %}

{% step %}
### Combine them

Turn both on. Together they're touchier, so you may need to lower each gain a little.

**Check it:** the robot settles on both. If it starts to wobble, lower the gains about 20% from where wobbling starts.
{% endstep %}
{% endstepper %}

## Read more

* [Tuning workflow overview](tuning-workflow-overview.md)
* [Crosshair calibration](crosshair-calibration.md)
* [How do I tune the pose filter?](../how-to-guides/how-do-i-tune-the-pose-filter.md): the equivalent tuning problem when driving off a pose estimate instead of a target's angles.
