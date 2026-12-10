---
icon: scale-balanced
---

# Pose estimation and filtering

A **pose estimate** is a camera's guess at where the robot is. This page explains where the guesses come from, why some get thrown out, and how much the rest are trusted.

![How a camera finds the robot: the camera sees AprilTag 7 and how far away it is, the field map says where tag 7 is, so the robot must be where the arrow points.](../.gitbook/assets/how-vision-finds-the-robot.png)

## Where an estimate comes from

Each camera frame with AprilTags can produce one [`VisionPoseEstimate`](https://yall.yassrobotics.com/api-reference/java-reference/yall.results/vision-pose-estimate). How the wrapper makes it depends on the vendor and the [pose estimation mode](../how-to-guides/how-do-i-choose-a-pose-estimation-mode.md):

* **Limelight**
  * `TAGS_ONLY`: MegaTag1, blue origin
  * `HEADING_ASSISTED`: MegaTag2, blue origin
* **PhotonVision**
  * `TAGS_ONLY`: PhotonVision's coprocessor multi-tag result, then the lowest-ambiguity tag
  * `HEADING_ASSISTED`: PnP distance trig solve, then `TAGS_ONLY`
* **Synapse**
  * `TAGS_ONLY`: Synapse's field-space camera pose, moved to the robot with the camera offset
  * `HEADING_ASSISTED`: same as `TAGS_ONLY`
* **Simulation, any vendor**
  * `TAGS_ONLY`: PhotonVision's multi-tag result, then the lowest-ambiguity tag
  * `HEADING_ASSISTED`: PnP distance trig solve, then `TAGS_ONLY`
* **QuestNav headset**
  * `TAGS_ONLY`: The headset's tracked pose, moved to the robot with its mounting transform, once it has been told where the robot is. No AprilTags.
  * `HEADING_ASSISTED`: same

Every estimate is in WPILib's blue-origin field coordinates, whatever the alliance.

## What an estimate holds

* **`cameraName()`:** The camera that produced it
* **`pose()` / `pose2d()`:** The robot pose, in 3D or on the floor
* **`timestampSeconds()`:** When the image was captured, on `Timer.getMonotonicTimestamp()`'s timebase
* **`tagIds()` / `tagCount()`:** The AprilTags used
* **`averageTagDistanceMeters()`:** Average camera-to-tag distance
* **`ambiguity()`:** Single-tag pose ambiguity, 0 to 1. 0 for multi-tag estimates, NaN when the camera doesn't report it (Synapse)
* **`headingAssisted()`:** Whether the heading came from `setRobotOrientation`
* **`stdDevs()`:** x and y (meters) and heading (radians) standard deviations, for `addVisionMeasurement`

Always pass `timestampSeconds()` to `addVisionMeasurement`, never the current time. The pose estimator uses it to apply the measurement where the robot was when the image was taken.

## Why filter

Not every estimate is trustworthy. A single distant tag seen at a sharp angle can produce a pose that is present but wildly wrong. A single tag can also have two nearly equal solutions, one of them flipped (ambiguity). Feeding those to a pose estimator makes the robot's pose jump.

## The filter

![A field with six position guesses: one accepted, and five thrown out for being off the field, floating in the air, from tags too far away, too ambiguous, or taken while the robot spun too fast.](../.gitbook/assets/pose-filter-checks.png)

Every estimate goes through the camera's [`VisionPoseFilter`](https://yall.yassrobotics.com/api-reference/java-reference/yall.filter/vision-pose-filter) in `update()`. The first failing check rejects it; the rest go to `getEstimatedPoses()`. Checks run in this order:

* **Non-finite pose**
  * Default: always on
  * Rejects when: the timestamp or pose holds a NaN or infinite number
* **No tags**
  * Default: always on
  * Rejects when: no tags were used
* **Tag count**
  * Default: 1
  * Rejects when: fewer tags were used
* **Age**
  * Default: 0.5 s
  * Rejects when: the image is older than the limit, or more than 50 ms in the future
* **Field bounds**
  * Default: 0.5 m
  * Rejects when: x or y is more than the margin outside the field
* **Height**
  * Default: 0.5 m
  * Rejects when: `
* **Tilt**
  * Default: off
  * Rejects when: roll or pitch is above the limit
* **Ambiguity**
  * Default: 0.2
  * Rejects when: a single-tag estimate's known ambiguity is above the limit
* **Tag area**
  * Default: off
  * Rejects when: a single-tag estimate's tag covers less of the image than the limit
* **Tag distance**
  * Default: 4 m single, 8 m multi
  * Rejects when: the average tag distance is above the limit for its tag count
* **Yaw rate**
  * Default: 720 °/s
  * Rejects when: the last yaw rate from `setRobotOrientation`, or with a yaw rate window the fastest around the picture's time, is above the limit
* **Pose jump**
  * Default: off
  * Rejects when: the estimate is further than the limit from the current pose

Field bounds use the field from the camera's config (`withField`), which defaults to WPILib's `Fields.DEFAULT_FIELD`.

A [QuestNav headset](../how-to-guides/how-do-i-use-a-questnav-headset.md) sees no tags, so its estimates only go through the checks that don't need them: non-finite pose, age, field bounds, height, tilt, pose jump and your own checks ([`checkWithoutTags`](https://yall.yassrobotics.com/api-reference/java-reference/yall.filter/vision-pose-filter#applying-the-filter)). They get the headset's own standard deviations.

Every check except "non-finite pose" and "no tags" turns off with `null`. While the robot is disabled, [pre-enable alignment](../how-to-guides/how-do-i-tune-the-pose-filter.md#line-up-before-the-match), if it's on, skips the pose jump check, requires its own tag count and trusts the heading, so the cameras can line the robot up before the match. See [How do I tune the pose filter?](../how-to-guides/how-do-i-tune-the-pose-filter.md)

### Your own checks

After the built-in checks, the filter runs any checks you add with `withCustomCheck`. Each needs a name: it becomes the rejection reason, and the filter stats count that check's rejections under it, so you can always see which check threw out what.

For example:

```java
filter.withCustomCheck("not in our half", estimate -> estimate.pose().getX() < 8.27);
```

### What it counts

Each camera's [`PoseFilterStats`](https://yall.yassrobotics.com/api-reference/java-reference/yall.filter/pose-filter-stats) counts what its filter accepts and rejects, by check, and measures how much the accepted poses wobble. That wobble is the camera's real standard deviation. See [Measuring standard deviations](../tutorials/measuring-standard-deviations.md).

## Standard deviations

A **standard deviation** says how far off a guess might be. The pose estimator moves the robot's position a lot for a guess with a small standard deviation, and barely at all for one with a big standard deviation.

Accepted estimates get standard deviations that grow with the square of the tag distance:

```
stdDev = base * (1 + d² / 30)
```

* The base is `(4 m, 4 m, 8 rad)` for one tag and `(0.5 m, 0.5 m, 1 rad)` for several: more tags constrain the solve better.
* `d` is the average tag distance in meters. A tag 3 m away scales the base by 1.3; one 6 m away by 2.2.
* Heading-assisted estimates get a heading standard deviation of 1,000,000 rad, so the pose estimator ignores their heading, which is the gyro's anyway.

Change all of these with `withStdDevs(...)` and `withHeadingAssistedThetaStdDev(Radians.of(...))`. `withStdDevScale(...)` and `withHighTagCountBoost(...)` then multiply the x and y standard deviations, for example to trust vision more while lining up or when a guess used many tags.

To use a formula of your own instead, give the filter one with [`withStdDevCalculator(...)`](https://yall.yassrobotics.com/api-reference/java-reference/yall.filter/vision-pose-filter#standard-deviations): it gets each accepted estimate and returns its three standard deviations. If it returns something unusable (`null`, NaN, zero or negative), that estimate falls back to the [standard formula](#standard-deviations).

## Limelight's own filter

A Limelight given a `PoseEstimateConfig` through `withVendorConfig` uses Limelight's rejection rules and standard deviations instead of YALL's. See [How do I use vendor-specific settings?](../how-to-guides/how-do-i-use-vendor-specific-settings.md#pose-estimate-config)

## Several cameras

![Two cameras guess the robot's position. The close camera is sure of itself (small circle); the far one is less sure (big circle). The pose estimator's pose sits close to the sure one.](../.gitbook/assets/two-cameras.png)

[`VisionSystem.addVisionMeasurements`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system) adds every camera's accepted estimates to your pose estimator, oldest first, one at a time. The pose estimator weighs each one by its standard deviations, so more trusted estimates pull harder, and applies each at the time its image was taken. Don't combine the cameras' estimates yourself first: that loses their timestamps and standard deviations. See [How do I use multiple cameras?](../how-to-guides/how-do-i-use-multiple-cameras.md#how-to-use-addvisionmeasurement)

## Read more

* [AprilTag Pose Estimation tutorial](../tutorials/apriltag-pose-estimation.md)
* [AprilTag localization tuning](../tuning/apriltag-and-megatag2-tuning.md)
* [ChArUco camera calibration](../tuning/charuco-camera-calibration.md): accurate intrinsics are what make the estimates accurate in the first place.
