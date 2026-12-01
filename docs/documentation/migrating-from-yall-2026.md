---
icon: route
---

# Upgrading from 2026 to 2027

YALL 2026 was Yet Another **Limelight** Library: Limelight only, reading its NetworkTables directly. YALL 2027 is Yet Another **Localization** Library: one camera API for PhotonVision, Limelight and Synapse cameras and QuestNav headsets, built on each maker's own library. The vendordep's name stayed the same, but the code changed, so go through the steps in order and build after each one.

If you need to look something up in the old library, it's kept at the [`pre-rewrite` tag](https://github.com/Yet-Another-Software-Suite/YALL/tree/pre-rewrite).

## Steps

{% stepper %}
{% step %}
### Move the project to WPILib 2027

YALL builds against WPILib 2027 and runs on the SystemCore. WPILib's classes moved to `org.wpilib.*` packages; WPILib's own 2027 docs list the changes.

**Check it:** the project builds on WPILib 2027 before you add YALL.
{% endstep %}

{% step %}
### Install the new vendordeps

Remove the old `yall.json`. Then install the new YALL vendordep, PhotonLib, WPILib's **CameraServer** and **AprilTag**, and **LimelightLib 2** for your Limelights. [How do I install YALL?](how-to-guides/how-do-i-install-yall.md) has the links.

**Check it:** the project builds with the new vendordeps.
{% endstep %}

{% step %}
### Change the imports

The old `limelight` package is gone. YALL's classes are in `yall`, and the Limelight itself is LimelightLib 2's `com.limelightvision.Limelight`. Delete each `import limelight...` line, then use VS Code's quick fix (**Ctrl+.**, or **Cmd+.** on macOS) on each class name to import its new version.

**Check it:** no `import limelight.` lines are left.
{% endstep %}

{% step %}
### Update the code

Change each old call to its new one, using the tables in [Old code to new](#old-code-to-new). [Before and after](#before-and-after) shows a whole camera.

**Check it:** the project builds, and the camera's estimates show on the Field widget in simulation.
{% endstep %}
{% endstepper %}

## Old code to new

### The camera

| YALL 2026 | YALL 2027 |
| --- | --- |
| `new Limelight("limelight")` | `new LimelightWrapper(new Limelight("limelight"), config)` ([`LimelightWrapper`](https://yall.yassrobotics.com/api-reference/java-reference/yall.cameras/limelight-wrapper)) |
| `limelight.getSettings()...save()` | A [`VisionCameraConfig`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-camera-config) passed to the wrapper |
| `withCameraOffset(Pose3d)` | `config.withRobotToCamera(forward, left, up, roll, pitch, yaw)` |
| `withRobotOrientation(...)` every loop | `camera.setRobotOrientation(heading, yawRate)` every loop, with your pose estimator's heading |
| `withPipelineIndex(index)` | `config.withPipelineIndex(index)`, or `camera.setPipelineIndex(index)` |

### Limelight-only settings

Settings only a Limelight has (LEDs, IMU mode, throttle, tag filters, crop, keystone, rewind, snapshots) are now methods on LimelightLib 2's `Limelight`, which you get from `camera.getCamera()`. For example:

```java
camera.getCamera().setLEDMode(LEDMode.FORCE_OFF);
camera.getCamera().setThrottle(150);
camera.getCamera().setPriorityTagIDOverride(7);
```

The same goes for reading data YALL doesn't cover, such as neural classifier results, barcodes, Python script data, and hardware and IMU readings. See [How do I use vendor-specific settings?](how-to-guides/how-do-i-use-vendor-specific-settings.md)

### Pose estimates

| YALL 2026 | YALL 2027 |
| --- | --- |
| `createPoseEstimator(EstimationMode.MEGATAG1)` | `config.withPoseEstimationMode(PoseEstimationMode.TAGS_ONLY)`, the default |
| `createPoseEstimator(EstimationMode.MEGATAG2)` | `config.withPoseEstimationMode(PoseEstimationMode.HEADING_ASSISTED)` |
| `poseEstimator.getPoseEstimate()` | `camera.addVisionMeasurements(poseEstimator)` to add every good estimate, or `camera.getEstimatedPose()` for the newest |
| `.pose`, `.timestampSeconds`, `.tagCount`, `.avgTagDist` | [`VisionPoseEstimate`](https://yall.yassrobotics.com/api-reference/java-reference/yall.results/vision-pose-estimate)'s `.pose()`, `.timestampSeconds()`, `.tagCount()`, `.averageTagDistanceMeters()` |
| Your own checks and standard deviations | Done for you: the [pose filter](understanding/pose-estimation-and-filtering.md) rejects bad estimates and fills in `.stdDevs()` |

### Targets

| YALL 2026 | YALL 2027 |
| --- | --- |
| `getLatestResults()` | `camera.getLatestResult()`, a [`VisionResult`](https://yall.yassrobotics.com/api-reference/java-reference/yall.results/vision-result) |
| `AprilTagFiducial`, `NeuralDetector`, `RetroreflectiveTape` | [`VisionTarget`](https://yall.yassrobotics.com/api-reference/java-reference/yall.results/vision-target), with `fiducialId()`, `classId()`, `confidence()`, `yawDegrees()`, `pitchDegrees()` and `areaPercent()` |
| `tx` | `camera.getBestTarget().get().yawDegrees()`, positive right, like `tx` |
| `ty` | `.pitchDegrees()`, **positive up**. A Limelight's `ty` is positive down, so flip its sign |

### Simulation

| YALL 2026 | YALL 2027 |
| --- | --- |
| `LimelightSim` | [`VisionSim`](https://yall.yassrobotics.com/api-reference/java-reference/yall.sim/vision-sim): call `VisionSim.getDefault().update(truePose)` every loop. Every camera is simulated |
| `LimelightSimSettings` | `config.withCameraModel(CameraModel.LIMELIGHT_4)`, or `config.withCameraProperties(...)` |
| `LimelightUtils` | WPILib geometry (`Pose3d`, `Transform3d`), and LimelightLib 2's `Limelight.toPose3D(...)` |
| `Limelight.setupPortForwardingUSB(index)` | Not needed on a SystemCore: use `Limelight.SYSTEMCORE_USB0` to `SYSTEMCORE_USB3`. See [How do I use a USB Limelight?](how-to-guides/how-do-i-use-a-usb-limelight.md) |

## Before and after

{% tabs %}
{% tab title="YALL 2026" %}
```java
Limelight limelight = new Limelight("limelight");
limelight.getSettings()
    .withLimelightLEDMode(LEDMode.PipelineControl)
    .withCameraOffset(new Pose3d(0.3, 0, 0.25, new Rotation3d(0, Math.toRadians(-15), 0)))
    .save();
LimelightPoseEstimator estimator = limelight.createPoseEstimator(EstimationMode.MEGATAG2);

// Every loop
limelight.getSettings().withRobotOrientation(orientation).save();
estimator.getPoseEstimate().ifPresent(estimate -> {
  if (estimate.tagCount > 0 && estimate.avgTagDist < 4) {
    poseEstimator.addVisionMeasurement(estimate.pose.toPose2d(), estimate.timestampSeconds);
  }
});
```
{% endtab %}

{% tab title="YALL 2027" %}
```java
VisionCamera camera =
    new LimelightWrapper(
        new Limelight("limelight"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.LIMELIGHT_4)
            .withRobotToCamera(Inches.of(12), Inches.zero(), Inches.of(10),
                               Degrees.zero(), Degrees.of(-15), Degrees.zero())
            .withPoseEstimationMode(PoseEstimationMode.HEADING_ASSISTED)); // MegaTag2
camera.getCamera().setLEDMode(LEDMode.PIPELINE_CONTROL);

// In Robot.robotPeriodic()
camera.setRobotOrientation(poseEstimator.getEstimatedPosition().getRotation(), gyroYawRate);
camera.update();
camera.addVisionMeasurements(poseEstimator); // filtered, with standard deviations
```
{% endtab %}
{% endtabs %}

## Read more

* [Basic Setup](tutorials/basic-setup.md)
* [How do I tune the pose filter?](how-to-guides/how-do-i-tune-the-pose-filter.md)
* [Measuring Standard Deviations](tutorials/measuring-standard-deviations.md)
* [Python & C++ Support](understanding/python-and-cpp-support.md)
