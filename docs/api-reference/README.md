---
icon: book-open
---

# Overview

Yet Another Localization Library (YALL) gives PhotonVision, Limelight and Synapse cameras one Java API for FRC robots. A camera object returns real results on the robot and simulated results in simulation, so the same code runs in both. Every camera is simulated with PhotonVision's camera simulation, whatever its vendor.

YALL builds against WPILib 2027 (alpha 8). This reference covers every public class. For tutorials, how-to guides and explanations, see the Documentation section of this site.

## Features

* [**`VisionCamera`**](java-reference/yall/vision-camera.md): one camera API for every vendor, through [`PhotonVisionWrapper`](java-reference/yall.cameras/photonvision-wrapper.md), [`LimelightWrapper`](java-reference/yall.cameras/limelight-wrapper.md) and [`SynapseWrapper`](java-reference/yall.cameras/synapse-wrapper.md)
* [**`VisionCameraConfig`**](java-reference/yall/vision-camera-config.md): camera position, pose estimation mode, pose filter, camera model, simulation, vendor configs and telemetry
* [**`VisionPoseFilter`**](java-reference/yall.filter/vision-pose-filter.md): pose estimate checks you can each tune or turn off, and standard deviations scaled by tag distance and count
* [**`VisionSystem`**](java-reference/yall/vision-system.md): several cameras, each estimate going to your pose estimator
* [**`VisionSim`**](java-reference/yall.sim/vision-sim.md) **and** [**`CameraModel`**](java-reference/yall.sim/camera-model.md): PhotonVision simulation for every camera, with presets from each camera's published specs
* **Results**: [`VisionResult`](java-reference/yall.results/vision-result.md), [`VisionTarget`](java-reference/yall.results/vision-target.md) and [`VisionPoseEstimate`](java-reference/yall.results/vision-pose-estimate.md), the same for every vendor

## Quick Navigation

* [Java API](java-reference/java-reference.md)
* [Python API](python-reference/python-reference.md) (the older Limelight-only library)

## Supported Hardware

| Vendor       | Library              | Wrapper                                                                      | Camera models                                                                                   |
| ------------ | -------------------- | ---------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------- |
| PhotonVision | PhotonLib (required) | [`PhotonVisionWrapper`](java-reference/yall.cameras/photonvision-wrapper.md) | `LUMA_P1`, `LUMA_P2`, `THRIFTYCAM`, `THRIFTIEST_CAM`, `ARDUCAM_OV9281`, `ELP_FISHEYE`           |
| Limelight    | LimelightLib 2       | [`LimelightWrapper`](java-reference/yall.cameras/limelight-wrapper.md)       | `LIMELIGHT_2`, `LIMELIGHT_2_PLUS`, `LIMELIGHT_3`, `LIMELIGHT_3A`, `LIMELIGHT_3G`, `LIMELIGHT_4` |
| Synapse      | SynapseLib           | [`SynapseWrapper`](java-reference/yall.cameras/synapse-wrapper.md)           | any USB camera, for example `THRIFTYCAM`, `THRIFTIEST_CAM`, `ARDUCAM_OV9281`, `ELP_FISHEYE`     |

YALL requires PhotonLib and WPILib's CameraServer and AprilTag vendordeps, which PhotonVision's simulation needs. LimelightLib 2 and SynapseLib are needed only for the cameras you construct. Any other camera can be simulated with PhotonVision camera properties.
