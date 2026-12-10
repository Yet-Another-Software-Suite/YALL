---
icon: java
---

# Overview

**Root package:** `yall`

```java
import yall.VisionCamera;
import yall.VisionCameraConfig;
import yall.cameras.PhotonVisionWrapper;
```

## Package layout

| Package          | Contents                                                                                                                                                                                                                                                          |
| ---------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `yall`           | [`VisionCamera`](yall/vision-camera.md), [`VisionCameraConfig`](yall/vision-camera-config.md), [`VisionSystem`](yall/vision-system.md), [`PoseEstimationMode`](yall/pose-estimation-mode.md), [`VisionFrame`](yall/vision-frame.md)                               |
| `yall.cameras`   | The vendor wrappers: [`PhotonVisionWrapper`](yall.cameras/photonvision-wrapper.md), [`LimelightWrapper`](yall.cameras/limelight-wrapper.md), [`SynapseWrapper`](yall.cameras/synapse-wrapper.md), [`QuestNavWrapper`](yall.cameras/questnav-wrapper.md); and [`PhotonVisionFrames`](yall.cameras/photonvision-frames.md) |
| `yall.filter`    | [`VisionPoseFilter`](yall.filter/vision-pose-filter.md), [`PoseFilterStats`](yall.filter/pose-filter-stats.md)                                                                                                                                                    |
| `yall.results`   | [`VisionResult`](yall.results/vision-result.md), [`VisionTarget`](yall.results/vision-target.md), [`VisionPoseEstimate`](yall.results/vision-pose-estimate.md)                                                                                                    |
| `yall.sim`       | [`VisionSim`](yall.sim/vision-sim.md), [`CameraModel`](yall.sim/camera-model.md)                                                                                                                                                                                  |
| `yall.telemetry` | [`VisionTelemetryConfig`](yall.telemetry/vision-telemetry-config.md), [`VisionTelemetryField`](yall.telemetry/vision-telemetry-field.md), [`TelemetryVerbosity`](yall.telemetry/telemetry-verbosity.md)                                                           |

## Where to start

Every use of YALL begins with one wrapped camera per physical camera:

```java
VisionCamera camera =
    new PhotonVisionWrapper(  // or LimelightWrapper / SynapseWrapper
        new PhotonCamera("front"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.ARDUCAM_OV9281)
            .withRobotToCamera(Inches.of(12), Inches.zero(), Inches.of(10),
                               Degrees.zero(), Degrees.of(-15), Degrees.zero()));
```

From there:

* [`update()`](yall/vision-camera.md#update-every-loop) reads new frames once per loop.
* [`getTargets()`](yall/vision-camera.md#targets) and [`getBestTarget()`](yall/vision-camera.md#targets) return [`VisionTarget`](yall.results/vision-target.md)s.
* [`getEstimatedPose()`](yall/vision-camera.md#pose-estimates) and [`addVisionMeasurements(poseEstimator)`](yall/vision-camera.md#pose-estimates) give [`VisionPoseEstimate`](yall.results/vision-pose-estimate.md)s that passed the [`VisionPoseFilter`](yall.filter/vision-pose-filter.md).
* [`getFilterStats()`](yall/vision-camera.md#pose-estimates) returns the [`PoseFilterStats`](yall.filter/pose-filter-stats.md): what the filter kept and threw out.
* [`VisionSystem`](yall/vision-system.md) does the same for several cameras.
* [`VisionSim.getDefault().update(truePose)`](yall.sim/vision-sim.md) runs the simulation.
* [`getCamera()`](yall/vision-camera.md#pass-through) returns the vendor's own camera object.

## Reference

* yall
  * [VisionCamera](yall/vision-camera.md)
  * [VisionCameraConfig](yall/vision-camera-config.md)
  * [VisionSystem](yall/vision-system.md)
  * [PoseEstimationMode](yall/pose-estimation-mode.md)
  * [VisionFrame](yall/vision-frame.md)
* yall.cameras
  * [PhotonVisionWrapper](yall.cameras/photonvision-wrapper.md)
  * [LimelightWrapper](yall.cameras/limelight-wrapper.md)
  * [SynapseWrapper](yall.cameras/synapse-wrapper.md)
  * [PhotonVisionFrames](yall.cameras/photonvision-frames.md)
* yall.filter
  * [VisionPoseFilter](yall.filter/vision-pose-filter.md)
  * [PoseFilterStats](yall.filter/pose-filter-stats.md)
* yall.results
  * [VisionResult](yall.results/vision-result.md)
  * [VisionTarget](yall.results/vision-target.md)
  * [VisionPoseEstimate](yall.results/vision-pose-estimate.md)
* yall.sim
  * [VisionSim](yall.sim/vision-sim.md)
  * [CameraModel](yall.sim/camera-model.md)
* yall.telemetry
  * [VisionTelemetryConfig](yall.telemetry/vision-telemetry-config.md)
  * [VisionTelemetryField](yall.telemetry/vision-telemetry-field.md)
  * [TelemetryVerbosity](yall.telemetry/telemetry-verbosity.md)
