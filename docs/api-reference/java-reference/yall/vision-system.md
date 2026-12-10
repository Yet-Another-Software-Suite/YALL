---
icon: layer-group
---

# VisionSystem

In short: several cameras working together, each estimate going to your pose estimator.

**Package:** `yall`

```java
public class VisionSystem implements AutoCloseable
```

Several [`VisionCamera`](vision-camera.md)s working together, from any mix of vendors.

To combine three cameras and update them every loop:

```java
VisionSystem vision = new VisionSystem(frontLimelight, backPhoton, sideSynapse);

// In Robot.robotPeriodic() (Commands v2 or v3):
public void robotPeriodic() {
  vision.setRobotOrientation(poseEstimator.getEstimatedPosition().getRotation(), gyroYawRate);
  vision.update();
  vision.addVisionMeasurements(poseEstimator);
}

// In Robot.simulationPeriodic() (Commands v2 or v3):
public void simulationPeriodic() {
  vision.updateSimulation(drivetrainSim.getPose());
}
```

`addVisionMeasurements(PoseEstimator)` calls the pose estimator's `addVisionMeasurement` once for every accepted estimate, with the estimate's own timestamp and standard deviations, so the pose estimator applies each at the moment its image was taken and trusts each camera as much as it should. For a drivetrain with its own `addVisionMeasurement` method, such as a YAMS `SwerveDrive`, use `forEachEstimatedPose`:

```java
vision.forEachEstimatedPose(
    estimate ->
        swerveDrive.addVisionMeasurement(
            estimate.pose2d(), estimate.timestampSeconds(), estimate.stdDevs()));
```

Don't combine the cameras' estimates before adding them: that loses their timestamps and standard deviations. See [How do I use multiple cameras?](https://yall.yassrobotics.com/documentation/how-to-guides/how-do-i-use-multiple-cameras#how-to-use-addvisionmeasurement)

***

## Constructor

```java
VisionSystem(VisionCamera... cameras)
```

| Parameter | Description |
| --- | --- |
| `cameras` | The cameras. |

***

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `update()` | `void` | Updates every camera, gathers their accepted estimates, oldest first, and checks which cameras are connected (see [Disconnected cameras](#disconnected-cameras)). Call once per loop. |
| [`update(double nowSeconds)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#update(double)) | `void` | The same, with the current `Timer.getMonotonicTimestamp()` given, for tests and log replay. |
| `updateSimulation(Pose2d robotPose)` | `void` | Updates each simulated world the cameras are in, once, with the robot's true pose. Call once per loop from `simulationPeriodic`. |
| `setRobotOrientation(Rotation3d orientation, AngularVelocity yawRate)` | `void` | Gives every camera the robot's orientation on the field: the yaw from your pose estimator, the roll and pitch from the gyro. |
| `setRobotOrientation(Rotation2d heading, AngularVelocity yawRate)` | `void` | Gives every camera the robot's heading on the field, your pose estimator's rotation, and its yaw rate. |
| `setRobotOrientation(Rotation2d heading)` | `void` | Gives every camera the robot's heading on the field, without a yaw rate. |
| `getCameras()` | `List<VisionCamera>` | The cameras in this system. |
| [`getCamera(String name)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#getCamera(java.lang.String)) | `Optional<VisionCamera>` | The camera with this name, or empty if there is none. |
| [`setPipelineIndex(String cameraName, int pipelineIndex)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#setPipelineIndex(java.lang.String,int)) | `boolean` | Switches the named camera's pipeline. `false` if there is no camera with that name. |
| `getEstimatedPoses()` | `List<VisionPoseEstimate>` | Every accepted estimate from every camera in the last `update()`, oldest first. |
| `forEachEstimatedPose(Consumer<VisionPoseEstimate> consumer)` | `void` | Passes every accepted estimate from the last `update()` to a consumer, oldest first. Use it for drivetrains with their own `addVisionMeasurement` method, passing each estimate's `pose2d()`, `timestampSeconds()` and `stdDevs()`. |
| `addVisionMeasurements(PoseEstimator<?> poseEstimator)` | `void` | Adds every accepted estimate from the last `update()` to a WPILib pose estimator, oldest first, with its timestamp and standard deviations. Call once per loop, after `update()`. |
| `close()` | `void` | Closes every camera and any disconnect alerts. |

***

## Disconnected cameras

`update()` notices when a camera stops sending data (its [`isConnected()`](vision-camera.md) turns false) and when it comes back. Use these to warn the drivers or to switch another camera over to AprilTags when one drops mid-match.

To react when a camera disconnects:

```java
VisionSystem vision =
    new VisionSystem(front, back, side)
        .withDisconnectDebounce(VisionSystem.DEFAULT_DISCONNECT_DEBOUNCE)
        .withDisconnectAlerts(true)
        // When any camera drops out, switch the side camera from game pieces to AprilTags.
        .onCameraDisconnected(camera -> side.setPipelineIndex(APRILTAG_PIPELINE))
        .onCameraReconnected(camera -> side.setPipelineIndex(OBJECT_PIPELINE));
```

`APRILTAG_PIPELINE` and `OBJECT_PIPELINE` are your own pipeline numbers. The callbacks run inside `update()`, so keep them short.

| Method or constant | Returns | Description |
| --- | --- | --- |
| [`DEFAULT_DISCONNECT_DEBOUNCE`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#DEFAULT_DISCONNECT_DEBOUNCE) | `Time` | 1.5 s. |
| [`withDisconnectDebounce(Time debounce)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#withDisconnectDebounce(org.wpilib.units.measure.Time)) | `VisionSystem` | How long a camera must stay disconnected before it counts, so a short NetworkTables hiccup doesn't set off the alert or callback. Off (0 s) by default; `null` turns it off. Throws `IllegalArgumentException` if negative or not finite. |
| [`withDisconnectAlerts(boolean enabled)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#withDisconnectAlerts(boolean)) | `VisionSystem` | Shows a high-priority WPILib `Alert`, "Vision camera '*name*' disconnected", in the `YALL` alert group for each disconnected camera, cleared when it reconnects. Off by default. |
| [`onCameraDisconnected(Consumer<VisionCamera> callback)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#onCameraDisconnected(java.util.function.Consumer)) | `VisionSystem` | Called once, from `update()`, when a camera becomes disconnected (after the debounce), with that camera. `null` removes it. |
| [`onCameraReconnected(Consumer<VisionCamera> callback)`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#onCameraReconnected(java.util.function.Consumer)) | `VisionSystem` | Called once, from `update()`, when a camera that was reported disconnected reconnects. `null` removes it. |
| [`getConnectedCameras()`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#getConnectedCameras()) | `List<VisionCamera>` | The cameras connected now, in the order they were given. |
| [`getDisconnectedCameras()`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#getDisconnectedCameras()) | `List<VisionCamera>` | The cameras disconnected now, in the order they were given. Unlike the alert and callback, this has no debounce. |
| [`getConnectedCameraCount()`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#getConnectedCameraCount()) | `int` | How many cameras are connected now. |
| [`hasConnectedCamera()`](https://yet-another-software-suite.github.io/YALL/javadocs/yall/VisionSystem.html#hasConnectedCamera()) | `boolean` | Whether at least one camera is connected. |

***

## Read more

* [VisionCamera](vision-camera.md)
* [VisionPoseEstimate](../yall.results/vision-pose-estimate.md)
