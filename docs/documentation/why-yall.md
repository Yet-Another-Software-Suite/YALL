---
icon: lightbulb
---

# Why YALL?

YALL gives every camera vendor one Java API, with simulation, pose filtering and telemetry built in. This page explains what each of those does for your robot.

## One API for every camera

PhotonVision, Limelight and Synapse each have their own library, and each one names things differently, measures angles differently and times its pictures differently. Switching cameras, or using two kinds on one robot, means writing your vision code twice. YALL lets you write it once.

YALL wraps each vendor's camera object in a [`VisionCamera`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-camera), the way YAMS wraps motor controllers:

```java
VisionCamera front = new PhotonVisionWrapper(new PhotonCamera("front"), frontConfig);
VisionCamera back = new LimelightWrapper(new Limelight("limelight-back"), backConfig);
VisionCamera side = new SynapseWrapper(new SynapseCamera("side"), sideConfig);
```

Every camera then reads the same way:

* **Targets** come back as [`VisionTarget`](https://yall.yassrobotics.com/api-reference/java-reference/yall.results/vision-target): yaw, pitch, area, AprilTag ID, object class and confidence.
* **Robot poses** come back as [`VisionPoseEstimate`](https://yall.yassrobotics.com/api-reference/java-reference/yall.results/vision-pose-estimate): pose, capture timestamp, tags used, tag distance, ambiguity and standard deviations.
* **Pipelines, connection state and the camera's position on the robot** use the same methods for every vendor.

## Simulation for every vendor

Limelight has no simulation of its own, and Synapse has its own. YALL simulates every camera the same way, with PhotonVision's camera simulation, so a robot with a mix of cameras runs in one simulated world. It works out what each camera would see from where the robot is, with a little noise and delay like a real camera. You can even watch it:

![The simulated view of the front camera while the robot drives: AprilTags and the field's outline, a crosshair, and the yaw and pitch of the tag nearest the middle.](.gitbook/assets/simulated-camera-view.gif)

## Pose filtering built in

Every pose estimate (a camera's guess at where the robot is) goes through a [`VisionPoseFilter`](https://yall.yassrobotics.com/api-reference/java-reference/yall.filter/vision-pose-filter) before your code gets it. It rejects estimates that are off the field, off the floor, too ambiguous, from tags too far away, taken while spinning, or too old. Each check has a default, can be tuned, and turns off when you pass `null`. Accepted estimates get standard deviations that grow with tag distance and shrink with tag count, ready for `addVisionMeasurement`. See [Pose estimation and filtering](understanding/pose-estimation-and-filtering.md).

## Several cameras, one pose

[`VisionSystem`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system) updates every camera and feeds each accepted estimate to your pose estimator's `addVisionMeasurement`, oldest first, each with its own timestamp and standard deviations, so the cameras it trusts more count for more. See [How do I use multiple cameras?](how-to-guides/how-do-i-use-multiple-cameras.md)

## The vendor library is still there

YALL covers what the vendors have in common. For everything else, `getCamera()` returns the vendor's own camera object, and `withVendorConfig(...)` passes vendor config objects through. See [How do I use vendor-specific settings?](how-to-guides/how-do-i-use-vendor-specific-settings.md)

## Telemetry you can see

Each camera publishes its accepted and rejected poses, why it last rejected one, its target count, latency and connection state under `YALL/<camera name>` in NetworkTables. Plot the accepted and rejected poses on a field in AdvantageScope or Elastic to see the filter working. See [Telemetry](understanding/telemetry.md).
