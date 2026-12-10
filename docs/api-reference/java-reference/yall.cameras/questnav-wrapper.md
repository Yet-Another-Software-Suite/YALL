---
icon: vr-cardboard
---

# QuestNavWrapper

In short: makes a QuestNav headset into a YALL [`VisionCamera`](../yall/vision-camera.md).

**Package:** `yall.cameras`

```java
public class QuestNavWrapper extends VisionCamera
```

A [QuestNav](https://questnav.gg) headset as a [`VisionCamera`](../yall/vision-camera.md): a Meta Quest on the robot that tracks its own pose with its cameras and IMU, through QuestNavLib. It sees no targets, but it gives robot pose estimates like a camera, so it works with [`VisionSystem`](../yall/vision-system.md), the pose filter and telemetry like every other camera. Needs the QuestNavLib vendordep. [Javadoc](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html)

To wrap a QuestNav headset:

```java
QuestNavWrapper quest =
    new QuestNavWrapper(
        new QuestNav(),
        new VisionCameraConfig()
            // Where the headset is on the robot: 10" behind center, 14" up, facing backward.
            .withRobotToCamera(Inches.of(-10), Inches.zero(), Inches.of(14),
                               Degrees.zero(), Degrees.zero(), Degrees.of(180)));

// Once the robot's pose is known, such as at the start of autonomous:
quest.setRobotPose(poseEstimator.getEstimatedPosition());
```

For a walkthrough, see [How do I use a QuestNav headset?](https://yall.yassrobotics.com/documentation/how-to-guides/how-do-i-use-a-questnav-headset)

***

## Constructor

```java
QuestNavWrapper(QuestNav questNav, VisionCameraConfig config)
```

| Parameter | Description |
| --- | --- |
| `questNav` | The QuestNav object. Throws `NullPointerException` if null. |
| `config` | The headset's config. Its robot-to-camera transform is where the headset is on the robot. |

Throws `IllegalArgumentException` if the config has a vendor config: QuestNav takes none. Use `getCamera()` for QuestNav settings.

***

## Constants

| Constant | Value | Description |
| --- | --- | --- |
| [`NAME`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html#NAME) | `"QuestNav"` | The camera name its estimates and telemetry are reported under. |

***

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| [`setRobotPose(Pose2d robotPose)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html#setRobotPose(org.wpilib.math.geometry.Pose2d)) | `void` | Tells the headset where the robot is, on the floor, which puts its poses on the field. Estimates are rejected until the headset confirms the reset. |
| [`setRobotPose(Pose3d robotPose)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html#setRobotPose(org.wpilib.math.geometry.Pose3d)) | `void` | The same, in 3D. Throws `NullPointerException` if `robotPose` is null. |
| [`trustCurrentPose()`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html#trustCurrentPose()) | `void` | Accepts the pose the headset already has, without resetting it. Use it when the robot program restarted while the headset kept tracking, such as after a brownout mid-match. |
| [`isPoseSet()`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html#isPoseSet()) | `boolean` | Whether the headset's poses are on the field: it confirmed a reset (or `trustCurrentPose()` was called), and no newer reset is waiting for its response. |
| [`isTracking()`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html#isTracking()) | `boolean` | Whether the headset is tracking its pose. A simulated headset tracks unless its world is blacked out. |
| [`withStdDevs(Distance xy, Angle heading)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html#withStdDevs(org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle)) | `QuestNavWrapper` | The standard deviations given to accepted estimates. Defaults to QuestNav's recommended 2 cm and 2°. Throws `IllegalArgumentException` unless both are finite and positive. |
| [`getStdDevs()`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html#getStdDevs()) | `Matrix<N3, N1>` | Those standard deviations: x (m), y (m) and heading (rad). |
| [`getCamera()`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html#getCamera()) | `QuestNav` | The QuestNav object, for QuestNav's own settings and callbacks such as `onTrackingLost`. |
| [`close()`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/cameras/QuestNavWrapper.html#close()) | `void` | Closes the wrapper's pose reset subscribers, then everything [`VisionCamera.close()`](../yall/vision-camera.md#pass-through) closes. |

Every other method comes from [`VisionCamera`](../yall/vision-camera.md).

***

## Behavior

* **Pose resets:** the Quest tracks its pose from where its tracking started, not on the field, so its estimates are rejected with `"pose not set"` until `setRobotPose` (or `trustCurrentPose`). From each reset until the headset confirms it, they are rejected with `"pose reset pending"`, and so is any frame captured before the confirmation. A reset sent with `QuestNav.setPose` directly is followed too, once the wrapper exists.
* **Lost tracking:** frames taken while the headset has lost tracking are rejected with `"not tracking"`.
* **App restarts:** when the QuestNav app restarts, its frame count starts over and so does its tracking, so its estimates are rejected with `"pose not set"` until the next reset. A reset still waiting for a response is dropped.
* **Pose filter:** estimates are checked with [`VisionPoseFilter.checkWithoutTags`](../yall.filter/vision-pose-filter.md#apply-the-filter): the non-finite pose, age, field bounds, height, tilt, pose jump and custom checks apply, and the tag checks don't.
* **Standard deviations:** accepted estimates get the wrapper's `withStdDevs`, not the pose filter's.
* **Pose estimates:** the Quest's pose, moved back to the robot's center by the robot-to-camera transform. An error in the headset's measured yaw turns every estimate.
* **Timestamps:** QuestNav's frame time on the NetworkTables server clock, which on the robot is the same monotonic clock as `Timer.getMonotonicTimestamp()`.
* **Updating:** `update()` calls `QuestNav.commandPeriodic()` and reads `QuestNav.getAllUnreadPoseFrames()`. Don't call either elsewhere: each frame is handed out only once. QuestNav's own callbacks still fire.
* **Pipeline and connection:** the headset has no pipelines, so pipeline settings are ignored. Connected while QuestNav reports it connected.
* **Simulation:** the headset reports the robot's true pose from its [`VisionSim`](../yall.sim/vision-sim.md) world, in a tracking frame that starts where the robot was on the first update, as a real headset's does. `setRobotPose` resets it at once. The simulated headset doesn't read `QuestNav.setPose`, so use the wrapper's `setRobotPose` in simulation. The world's blackouts and dropouts drop the headset's frames too.

***

## Read more

* [How do I use a QuestNav headset?](https://yall.yassrobotics.com/documentation/how-to-guides/how-do-i-use-a-questnav-headset)
* [VisionCamera](../yall/vision-camera.md)
* [VisionPoseFilter](../yall.filter/vision-pose-filter.md)
* [QuestNav's documentation](https://questnav.gg)
