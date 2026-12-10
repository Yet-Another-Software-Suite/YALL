---
icon: vr-cardboard
---

# How do I use a QuestNav headset?

A [QuestNav](https://questnav.gg) headset is a Meta Quest mounted on the robot. It tracks its own position with its cameras and IMU, many times a second, without seeing any AprilTags. YALL treats it like another camera: [`QuestNavWrapper`](https://yall.yassrobotics.com/api-reference/java-reference/yall.cameras/questnav-wrapper) is a [`VisionCamera`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-camera), so its estimates reach your pose estimator through the same [`VisionSystem`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system) as your cameras.

**Before you start:** set up the headset and the QuestNav app with [QuestNav's own guide](https://questnav.gg), and have a working [`VisionSystem`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system) feeding your pose estimator, as in [How do I use multiple cameras?](how-do-i-use-multiple-cameras.md)

## How it differs from a camera

A camera finds the robot on the field from AprilTags. The headset only tracks how far it has moved since its tracking started, so its positions mean nothing on the field until you tell it where the robot is with [`setRobotPose(...)`](https://yall.yassrobotics.com/api-reference/java-reference/yall.cameras/questnav-wrapper#methods). Until then YALL throws its estimates out. A good moment is the start of autonomous, once your AprilTag cameras have lined the pose estimator up with the field while the robot was disabled.

{% stepper %}
{% step %}
### Add QuestNavLib

QuestNav hasn't released a 2027 version yet, so install its 2027 build: **WPILib: Manage Vendor Libraries**, then **Install new library (online)**, and paste:

```
https://maven.questnav.gg/snapshots/gg/questnav/questnavlib-json/0c439a7-dev/questnavlib-json-0c439a7-dev.json
```

Put the matching QuestNav app on the headset.

**Check it:** the project builds with `import gg.questnav.questnav.QuestNav;`.
{% endstep %}

{% step %}
### Measure where the headset is

Measure from the robot's center on the floor to the headset: forward, left and up, then which way it faces. The Quest reports its own position, and YALL moves it back to the robot's center with this transform, so measure carefully: an error in the headset's yaw turns every estimate.

**Check it:** you have six numbers with units, such as 10 in behind center (forward -10 in), 0 in left, 14 in up, facing backward (yaw 180°).
{% endstep %}

{% step %}
### Wrap the headset and add it to the vision system

In `Robot.java` (Commands v2 or v3), next to your cameras:

```java
QuestNavWrapper quest =
    new QuestNavWrapper(
        new QuestNav(),
        new VisionCameraConfig()
            // forward, left, up, then roll, pitch, yaw
            .withRobotToCamera(Inches.of(-10), Inches.zero(), Inches.of(14),
                               Degrees.zero(), Degrees.zero(), Degrees.of(180)));

VisionSystem vision = new VisionSystem(front, back, quest);
```

The six numbers are placeholders: use the ones you measured. Keep calling `vision.update()` and `vision.addVisionMeasurements(...)` every loop as before; don't call `QuestNav.commandPeriodic()` or `getAllUnreadPoseFrames()` yourself, since [`update()`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system#methods) does.

**Check it:** with the robot on and the headset connected, `YALL/QuestNav/connected` in NetworkTables is true, and `YALL/QuestNav/rejectionReason` is `pose not set`.
{% endstep %}

{% step %}
### Tell the headset where the robot is

For example:

```java
@Override
public void autonomousInit() {
  // The AprilTag cameras lined the pose estimator up while disabled; tell the headset.
  quest.setRobotPose(poseEstimator.getEstimatedPosition());
}
```

If you start from a known spot instead, pass that pose. In simulation, call it too: the simulated headset starts from its own origin, like a real one.

**Check it:** a moment later, [`quest.isPoseSet()`](https://yall.yassrobotics.com/api-reference/java-reference/yall.cameras/questnav-wrapper#methods) is true, the rejection reason stops changing, and the headset's estimates on the Field widget sit on the robot.
{% endstep %}
{% endstepper %}

## How much YALL trusts it

* **Standard deviations** default to QuestNav's recommended 2 cm and 2°. Change them with [`quest.withStdDevs(Meters.of(0.02), Degrees.of(2))`](https://yall.yassrobotics.com/api-reference/java-reference/yall.cameras/questnav-wrapper#methods). The pose filter's tag-based standard deviations don't apply to the headset.
* **The pose filter** runs only the checks that don't need tags: non-finite pose, age, field bounds, height, tilt, pose jump and your own checks. See [Pose estimation and filtering](../understanding/pose-estimation-and-filtering.md).

## After a restart

* **The QuestNav app restarted:** its tracking starts over, so its estimates are rejected (`pose not set`) until the next `setRobotPose(...)`.
* **The robot program restarted** (a brownout mid-match) while the headset kept tracking: [`quest.trustCurrentPose()`](https://yall.yassrobotics.com/api-reference/java-reference/yall.cameras/questnav-wrapper#methods) accepts the pose the headset already has, without moving it.

## If it did not work

The headset's rejection reason (`YALL/QuestNav/rejectionReason` in NetworkTables, or [`getLastRejectionReason()`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-camera)) says why its estimates are thrown out:

* **`pose not set`**
  * What it means: The headset hasn't been told where the robot is, or the QuestNav app restarted.
  * Fix: Call `setRobotPose(...)`.
* **`pose reset pending`**
  * What it means: A reset was sent, and the headset hasn't confirmed it yet. Frames from before the confirmation are thrown out too.
  * Fix: Wait a moment. If it never clears, check the headset is connected and the QuestNav app is running.
* **`not tracking`**
  * What it means: The headset lost tracking: it can't see enough of the room, or it is covered.
  * Fix: Check its cameras are clear and the area is lit.
* **`too far from the current pose`, `off the field`**
  * What it means: The estimate disagrees with the robot's pose, often because the headset's mounting transform is wrong.
  * Fix: Measure the headset's position and yaw again.

* **`QuestNav` can't be found:** the QuestNavLib vendordep is missing.
* **The estimates move the wrong way when the robot turns:** the headset's yaw in `withRobotToCamera` is wrong.

## Read more

* [QuestNavWrapper](https://yall.yassrobotics.com/api-reference/java-reference/yall.cameras/questnav-wrapper)
* [How do I use multiple cameras?](how-do-i-use-multiple-cameras.md)
* [QuestNav's documentation](https://questnav.gg)
