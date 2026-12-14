---
icon: plug
---

# PhotonVisionWrapper

In short: makes a PhotonVision camera into a YALL [`VisionCamera`](../yall/vision-camera.md).

**Package:** `yall.cameras`

```java
public class PhotonVisionWrapper extends VisionCamera
```

A PhotonVision camera as a [`VisionCamera`](../yall/vision-camera.md). Needs PhotonLib, which YALL requires anyway.

To wrap a PhotonVision camera:

```java
VisionCamera camera =
    new PhotonVisionWrapper(
        new PhotonCamera("front"),
        new VisionCameraConfig().withCameraModel(CameraModel.LUMA_P1));
```

***

## Constructor

```java
PhotonVisionWrapper(PhotonCamera camera, VisionCameraConfig config)
```

| Parameter | Description              |
| --------- | ------------------------ |
| `camera`  | The PhotonVision camera. |
| `config`  | The camera's config.     |

Throws `IllegalArgumentException` if the config has a vendor config: PhotonVision takes none. Use `getCamera()` for PhotonVision settings.

***

## Methods

| Method                     | Returns               | Description                                                                                                                                                                                                    |
| -------------------------- | --------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `getCamera()`              | `PhotonCamera`        | The PhotonVision camera.                                                                                                                                                                                       |
| `getPhotonPoseEstimator()` | `PhotonPoseEstimator` | PhotonVision's pose estimator for this camera's real results, for settings YALL doesn't cover. In simulation, the simulated results have their own: [`getSimulatedPoseEstimator()`](../yall/vision-camera.md). |

Every other method comes from [`VisionCamera`](../yall/vision-camera.md).

***

## Behavior

* **Results:** read with `PhotonCamera.getAllUnreadResults()`, which hands each result out only once. Let the wrapper read them; read results from the wrapper, not from `getCamera()`.
* **Pose estimates:** from the wrapper's own `PhotonPoseEstimator`, through [`PhotonVisionFrames`](photonvision-frames.md): the coprocessor's multi-tag result, then the lowest-ambiguity tag. With `HEADING_ASSISTED`, the PnP distance trig solve comes first. `setRobotOrientation` adds heading data to it, and `setRobotToCamera` moves its camera offset.
* **Simulation:** the camera's PhotonVision simulation ([`getCameraSim()`](../yall/vision-camera.md)) publishes to this same `PhotonCamera`, so code that uses `getCamera()` directly gets simulated results too.
* **Pipeline and connection:** `PhotonCamera.setPipelineIndex`, `getPipelineIndex` and `isConnected`.
* **Default camera model:** [`CameraModel.ARDUCAM_OV9281`](../yall.sim/camera-model.md).

***

## Read more

* [VisionCamera](../yall/vision-camera.md)
* [LimelightWrapper](limelight-wrapper.md)
* [SynapseWrapper](synapse-wrapper.md)
* [PhotonVisionFrames](photonvision-frames.md)
