---
icon: filter
---

# VisionPoseFilter

In short: throws out pose guesses that can't be right, and says how much to trust the rest.

**Package:** `yall.filter`

```java
public class VisionPoseFilter
```

Decides which vision pose estimates to trust, and how much. Every [`VisionCamera`](../yall/vision-camera.md) runs its estimates through the filter in its config. Each `withX` method sets one check and returns `this` for chaining. Pass `null` to turn the check off, and read it back with its `getX` method, which returns an `Optional`.

To give a camera a stricter filter:

```java
new VisionCameraConfig()
    .withPoseFilter(new VisionPoseFilter()
        .withMaxAmbiguity(0.15)       // tighter than the default
        .withMaxTilt(Degrees.of(10))  // on; off by default
        .withMaxYawRate(null));       // off
```

***

## Constructors

| Constructor | Description |
| --- | --- |
| `VisionPoseFilter()` | A filter with the default checks below. |
| `static acceptAll()` | A filter with every check off. It accepts every estimate that used a tag. |

***

## Checks and defaults

An estimate whose timestamp or pose holds a NaN or infinite number is always rejected first, with `"non-finite pose"`. Then estimates that used no tags are rejected, with `"no tags"`. The checks run in this order, and the first to fail gives the rejection reason.

| Method | Default | Rejects an estimate when | Reason |
| --- | --- | --- | --- |
| `withMinTagCount(Integer tagCount)` | 1 | it used fewer tags | `"too few tags"` |
| `withMaxAge(Time maxAge)` | 0.5 s | its image is older than the limit, or more than 0.05 s in the future | `"too old"`, `"timestamp in the future"` |
| `withFieldBounds(Distance margin)` | 0.5 m | the robot would be more than the margin off the field | `"off the field"` |
| `withMaxHeightError(Distance maxHeightError)` | 0.5 m | the robot origin would be further than the limit above or below the floor | `"off the floor"` |
| `withMaxTilt(Angle maxTilt)` | Off | the robot would be rolled or pitched past the limit. Leave it off if the robot drives over ramps or bumps. | `"tilted"` |
| `withMaxAmbiguity(Double ambiguity)` | 0.2 | a single-tag estimate's ambiguity is above the limit. Multi-tag estimates, and cameras that don't report ambiguity, aren't checked. | `"ambiguous"` |
| `withMinSingleTagArea(Double minAreaPercent)` | Off | a single-tag estimate's tag covers less of the image than the limit, a percentage from 0 to 100. Multi-tag estimates, and cameras that don't report target area, aren't checked. | `"tags too small"` |
| `withMaxTagDistance(Distance maxSingleTagDistance, Distance maxMultiTagDistance)` | 4 m for one tag, 8 m for several | the average tag distance is above the limit. Each limit turns off on its own with `null`. | `"tags too far"` |
| `withMaxYawRate(AngularVelocity maxYawRate)` | 720 °/s | the robot spun faster than the limit. Needs the yaw rate from `setRobotOrientation`; without it, estimates aren't checked. With `withYawRateWindow`, the limit applies to the fastest yaw rate around the image's timestamp. | `"spinning too fast"` |
| `withYawRateWindow(Time halfWindow)` | Off | changes the yaw rate check: instead of the last yaw rate, it uses the fastest yaw rate recorded from `halfWindow` before to `halfWindow` after the image was taken. Catches a spin that ended before the frame arrived. Needs `withMaxYawRate` on. | |
| `withMaxDistanceFromPose(Supplier<Pose2d> currentPose, Distance maxDistance)` | Off | the estimate is further than the limit from the robot's current pose. `null` for either argument turns it off. Turn it on only once the robot's pose is right. Skipped during [pre-enable alignment](#pre-enable-alignment). | `"too far from the current pose"` |

`acceptAll()` turns these all off, including the yaw rate window and pre-enable alignment.

***

## Pre-enable alignment

| Method | Default | Description |
| --- | --- | --- |
| `withPreEnableAlignment(BooleanSupplier isEnabled, Integer minPreEnableTags, Angle preEnableThetaStdDev)` | Off | While `isEnabled` returns false, so while the robot is disabled, the filter lets vision snap the pose to the field: it skips `withMaxDistanceFromPose`, requires `minPreEnableTags` tags in place of `withMinTagCount` (`null` for 2), and gives accepted estimates a heading standard deviation of `preEnableThetaStdDev` (`null` for 2°), so multi-tag solves set the robot's heading before the match. `null` for `isEnabled` turns it off. |
| `isPreEnableAlignmentActive()` | | `true` when pre-enable alignment is on and the robot is disabled. |

To reject estimates far from the current pose, and align before the match starts:

```java
new VisionPoseFilter()
    .withMaxDistanceFromPose(poseEstimator::getEstimatedPosition, Meters.of(1))
    .withPreEnableAlignment(RobotState::isEnabled, 2, Degrees.of(2));
```

***

## Custom checks

Add checks of your own. They run after the built-in ones, in the order they were added.

| Method | Returns | Description |
| --- | --- | --- |
| `withCustomCheck(String name, Predicate<VisionPoseEstimate> accepts)` | `VisionPoseFilter` | Adds a check: `accepts` returns true to accept an estimate. The name is required: it is the rejection reason, and [`PoseFilterStats`](pose-filter-stats.md) counts the check's rejections under it. A check with the same name is replaced; `null` for `accepts` removes it. Throws `IllegalArgumentException` if the name is null or blank. |
| `getCustomChecks()` | `Map<String, Predicate<VisionPoseEstimate>>` | The custom checks by name, in the order they were added. |

To add a check of your own:

```java
new VisionPoseFilter()
    .withCustomCheck("not in our half", estimate -> estimate.pose().getX() < 8.27);
```

***

## Standard deviations

Accepted estimates get standard deviations of `base * (1 + d² / distanceDivisor)`, where `d` is the average tag distance in meters. The x and y standard deviations are then multiplied by `withStdDevScale`'s scale, and by `withHighTagCountBoost`'s when enough tags were used. To measure your camera's real base, see [`PoseFilterStats.getSuggestedBaseStdDevs`](pose-filter-stats.md).

| Method | Default | Description |
| --- | --- | --- |
| `withStdDevs(Matrix<N3, N1> singleTagBase, Matrix<N3, N1> multiTagBase, double distanceDivisor)` | (4, 4, 8) for one tag, (0.5, 0.5, 1) for several, divisor 30 | Base standard deviations of x (m), y (m) and heading (rad). A smaller divisor makes distant tags count for less. |
| `withStdDevScale(double xyScale)` | 1 | Multiplies the x and y standard deviations of every accepted estimate, for example to trust vision more while lining up. Must be positive. |
| `withStdDevScale(DoubleSupplier xyScaleSupplier)` | 1 | The same, with a scale read each time, so it can change with what the robot is doing. `null` sets it back to 1. A non-positive value counts as 1. |
| `withHighTagCountBoost(Integer minTags, Double xyScale)` | Off | Multiplies the x and y standard deviations again when an estimate used at least `minTags` tags (2 or more), for example `0.35` to trust a 3-tag solve more. `null` for either argument turns it off. |
| `withHeadingAssistedThetaStdDev(Angle thetaStdDev)` | 1e6 rad | Heading standard deviation for heading-assisted estimates (Limelight MegaTag2, PhotonVision's trig solve). Their heading is the gyro's, so it should carry almost no weight. |
| [`withStdDevCalculator(Function<VisionPoseEstimate, Matrix<N3, N1>> calculator)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/filter/VisionPoseFilter.html#withStdDevCalculator(java.util.function.Function)) | Off | Your own formula in place of the one above: it gets each accepted estimate and returns its x (m), y (m) and heading (rad) standard deviations. If it returns `null`, or any value that is not finite and positive, that estimate gets the built-in formula instead. `null` turns it off. |
| [`applySuggestedBaseStdDevs(PoseFilterStats stats, long minSamples, Matrix<N3, N1> minBase, Matrix<N3, N1> maxBase)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/filter/VisionPoseFilter.html#applySuggestedBaseStdDevs(yall.filter.PoseFilterStats,long,org.wpilib.math.linalg.Matrix,org.wpilib.math.linalg.Matrix)) | | Sets the several-tag base from [`PoseFilterStats.getSuggestedBaseStdDevs`](pose-filter-stats.md), each value clamped between `minBase` and `maxBase`, once `stats` has at least `minSamples` accepted estimates. Returns `true` if it changed the base. Use it after a standing-still calibration run. Throws `IllegalArgumentException` if `minSamples` is below 2, or the bounds aren't finite, positive and in order. |

To use your own standard deviation formula:

```java
// Trust distant tags less than the built-in formula does: d^1.5, divided by the tag count.
filter.withStdDevCalculator(estimate -> {
  double d = estimate.averageTagDistanceMeters();
  double xy = 0.1 * Math.pow(d, 1.5) / estimate.tagCount();
  return VecBuilder.fill(xy, xy, 10 * xy);
});
```

***

## Getters

Each returns the check's setting, or empty if the check is off.

| Method | Returns |
| --- | --- |
| `getFieldBoundsMargin()` | `Optional<Distance>` |
| `getMaxHeightError()` | `Optional<Distance>` |
| `getMaxTilt()` | `Optional<Angle>` |
| `getMaxAmbiguity()` | `Optional<Double>` |
| `getMinTagCount()` | `Optional<Integer>` |
| `getMaxSingleTagDistance()` | `Optional<Distance>` |
| `getMaxMultiTagDistance()` | `Optional<Distance>` |
| `getMaxYawRate()` | `Optional<AngularVelocity>` |
| `getMaxAge()` | `Optional<Time>` |
| `getMaxDistanceFromPose()` | `Optional<Distance>` |
| `getMinSingleTagArea()` | `Optional<Double>` |
| `getYawRateWindow()` | `Optional<Time>` |
| `getHighTagCountBoostMinTags()` | `Optional<Integer>` |
| `getDistanceDivisor()` | `double` (the standard deviation formula's divisor, not optional) |

***

## Apply the filter

Cameras call these; robot code rarely needs to.

| Method | Returns | Description |
| --- | --- | --- |
| `check(VisionPoseEstimate estimate, Field field, double nowSeconds, double yawRateDegreesPerSecond)` | `Optional<String>` | Why the estimate was rejected, or empty if it passes every enabled check. `field` is for the bounds check; `null` skips it. `nowSeconds` is the current `Timer.getMonotonicTimestamp()`. `yawRateDegreesPerSecond` is `NaN` if unknown. |
| `check(VisionPoseEstimate estimate, Field field, double nowSeconds, double yawRateDegreesPerSecond, double averageTagAreaPercent)` | `Optional<String>` | The same, with the average image area of the frame's AprilTags for `withMinSingleTagArea`, or `NaN` if unknown. AprilTag cameras call this one. |
| [`checkWithoutTags(VisionPoseEstimate estimate, Field field, double nowSeconds)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/filter/VisionPoseFilter.html#checkWithoutTags(yall.results.VisionPoseEstimate,org.wpilib.fields.Field,double)) | `Optional<String>` | For a pose source that doesn't use AprilTags, such as a [QuestNav headset](../yall.cameras/questnav-wrapper.md). Runs only the checks that don't need tags: non-finite pose, age, field bounds, height, tilt, pose jump and the custom checks. An estimate with no tags isn't rejected for it. |
| `recordYawRate(double timestampSeconds, double yawRateDegreesPerSecond)` | `void` | Records a yaw rate for `withYawRateWindow`. [`VisionCamera.setRobotOrientation`](../yall/vision-camera.md) calls it; it keeps the last 64. |
| `applyStdDevs(VisionPoseEstimate estimate)` | [`VisionPoseEstimate`](../yall.results/vision-pose-estimate.md) | The estimate with its standard deviations filled in. |

***

## Read more

* [VisionPoseEstimate](../yall.results/vision-pose-estimate.md)
* [PoseFilterStats](pose-filter-stats.md)
* [VisionCameraConfig](../yall/vision-camera-config.md)
