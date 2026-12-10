---
icon: layer-group
---

# How do I use multiple cameras?

More cameras see more AprilTags, so the robot finds its position more often.

![After 10 seconds of driving with a front, back and side camera: the blue path with cameras ends 1.5 cm from the true black path, while the red wheels-only path ends 9.7 cm off. Dots show each camera's guesses.](../.gitbook/assets/vision-corrects-odometry.png)

Put the cameras in a [`VisionSystem`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system). They can be any mix of vendors.

For example:

```java
VisionCamera front = new PhotonVisionWrapper(new PhotonCamera("front"), frontConfig);
VisionCamera back = new LimelightWrapper(new Limelight("limelight-back"), backConfig);
VisionCamera side = new SynapseWrapper(new SynapseCamera("side"), sideConfig);

VisionSystem vision = new VisionSystem(front, back, side);
```

A [QuestNav headset](how-do-i-use-a-questnav-headset.md) goes in the same [`VisionSystem`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system). Give every camera its own name and its own `withRobotToCamera`. Each camera keeps its own config, so each can have its own pose estimation mode and pose filter.

## Every loop

In `Robot.java` (Commands v2 or v3):

```java
@Override
public void robotPeriodic() {
  poseEstimator.update(gyro.getRotation2d(), getModulePositions());

  vision.setRobotOrientation(
      poseEstimator.getEstimatedPosition().getRotation(),
      DegreesPerSecond.of(gyroYawRateDegreesPerSecond));
  vision.update();
  vision.addVisionMeasurements(poseEstimator);
}

@Override
public void simulationPeriodic() {
  vision.updateSimulation(drivetrainSim.getPose());
}
```

* `update()` updates every camera.
* `addVisionMeasurements` calls your pose estimator's `addVisionMeasurement` once for every accepted estimate from every camera, oldest first, each with its own timestamp and standard deviations.
* `getEstimatedPoses()` returns the same list, and `forEachEstimatedPose(...)` passes each to your own code.

## Drivetrains with their own `addVisionMeasurement`

A YAMS `SwerveDrive`, a CTRE swerve drivetrain and most drivetrain libraries keep their own pose estimator and give you an `addVisionMeasurement` method. Pass each estimate to it:

```java
vision.update();
vision.forEachEstimatedPose(
    estimate ->
        swerveDrive.addVisionMeasurement(
            estimate.pose2d(), estimate.timestampSeconds(), estimate.stdDevs()));
```

## How to use `addVisionMeasurement`

![Two cameras guess the robot's position. The close camera is sure of itself (small circle); the far one is less sure (big circle). The pose estimator's pose sits close to the sure one.](../.gitbook/assets/two-cameras.png)

* **Every estimate, one at a time.** Don't average the cameras or pick the best one first. The pose estimator weighs each estimate against its odometry, so the camera it trusts more pulls harder, as in the picture.
* **The estimate's own `timestampSeconds()`, never the current time.** Each image was taken a few milliseconds ago, and each camera at a different moment. The pose estimator keeps a short history of odometry and applies each estimate where the robot was when its image was taken. Combining estimates first would give them one timestamp, so some of them would land in the wrong place while the robot moves.
* **The estimate's own `stdDevs()`.** The [pose filter](../understanding/pose-estimation-and-filtering.md) sets them from tag distance and tag count. A close, multi-tag estimate pulls hard; a far, single-tag one barely moves the pose.
* **Once per loop, after `update()`.** Update odometry, then the cameras, then add the estimates. The pose estimator's `getEstimatedPosition()` (or your drivetrain's `getPose()`) is the robot's pose: odometry and every camera together.

## When a camera disconnects

A camera can drop out mid-match: a loose Ethernet cable, a coprocessor rebooting. The others keep correcting the pose, but you'll want to know, and you may want another camera to take over its job. Set it up when you make the [`VisionSystem`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system):

```java
VisionSystem vision =
    new VisionSystem(front, back, side)
        // Wait 1.5 s before calling a camera disconnected, so a short hiccup doesn't count.
        .withDisconnectDebounce(VisionSystem.DEFAULT_DISCONNECT_DEBOUNCE)
        // A "Vision camera 'front' disconnected" alert on the dashboard.
        .withDisconnectAlerts(true)
        // When a camera drops out, switch the side camera from game pieces to AprilTags.
        .onCameraDisconnected(camera -> side.setPipelineIndex(APRILTAG_PIPELINE))
        .onCameraReconnected(camera -> side.setPipelineIndex(OBJECT_PIPELINE));
```

`APRILTAG_PIPELINE` and `OBJECT_PIPELINE` are your own pipeline numbers.

* [`withDisconnectDebounce(...)`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system#disconnected-cameras) sets how long a camera must stay disconnected before it counts. Without it, the alert and callback fire on the first loop the camera is missing.
* [`withDisconnectAlerts(true)`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system#disconnected-cameras) shows a WPILib alert for each disconnected camera in the `YALL` alert group, cleared when it reconnects.
* [`onCameraDisconnected(...)`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system#disconnected-cameras) and [`onCameraReconnected(...)`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system#disconnected-cameras) run once each time a camera drops out or comes back, inside `update()`, with that camera. Keep them short.
* [`getDisconnectedCameras()`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system#disconnected-cameras) and [`hasConnectedCamera()`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system#disconnected-cameras) say which cameras are missing right now, for your own logic or the dashboard.

**Check it:** unplug a camera's Ethernet cable with the robot on. After the debounce, the alert shows, and the callback switches the other camera's pipeline. Plug it back in and the alert clears.

## Several Limelights

Give each Limelight its own hostname in its web interface (for example `limelight-front`, `limelight-back`), and use that name in `new Limelight(...)`. On a SystemCore, USB-connected Limelights use `Limelight.SYSTEMCORE_USB0` to `SYSTEMCORE_USB3`.

## Read more

* [AprilTag Pose Estimation tutorial](../tutorials/apriltag-pose-estimation.md)
* [Pose estimation and filtering](../understanding/pose-estimation-and-filtering.md)
