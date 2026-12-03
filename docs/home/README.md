---
description: >-
  Yet Another Localization Library: one camera library for PhotonVision, Limelight
  and Synapse cameras and QuestNav headsets on FRC robots, with simulation for all of them
icon: house
layout:
  width: wide
  title:
    visible: true
  description:
    visible: true
  tableOfContents:
    visible: false
  outline:
    visible: false
  pagination:
    visible: false
  metadata:
    visible: false
  tags:
    visible: true
  actions:
    visible: true
  anchors:
    visible: false
---

# Yet Another Localization Library

<figure><img src=".gitbook/assets/yall-logo.png" alt="The YALL logo: a pixel-art green game controller in a cowboy hat, holding a blue camera." width="232"><figcaption></figcaption></figure>

**YALL** helps an FRC robot use its cameras to know where it is on the field and to find targets. It works with **PhotonVision**, **Limelight** and **Synapse** cameras and **QuestNav** headsets, and your code reads all of them the same way.

![A robot drives a figure of eight. The red wheels-only path drifts away from the black true path, while the blue path with cameras stays on it.](.gitbook/assets/vision-corrects-odometry.gif)

The black line is where a simulated robot really drove. Red is where it thinks it is from its wheels alone: it drifts. Blue adds three cameras through YALL and stays on track.

* **Works with every camera:** PhotonVision, Limelight and Synapse cameras, read the same way. A QuestNav headset's tracked pose joins them through the same API.
* **Test without a robot:** in simulation, YALL pretends to be each camera, using the published specs of every [Limelight](https://limelightvision.io/collections/products), the [Luma P1](https://luma.vision/products/p1) and [P2](https://luma.vision/products/luma-p2), the [ThriftyCam](https://www.thethriftybot.com/products/thriftycam), [Thriftiest Cam](https://www.thethriftybot.com/products/thriftiest-cam), [Arducam OV9281](https://andymark.com/products/arducam-camera) and [AndyMark ELP fisheye camera](https://andymark.com/products/elp-fisheye-lens-camera).
* **Throws out bad guesses:** a pose filter rejects camera guesses that can't be right, says how much to trust the rest, and counts what it threw out and why.
* **Many cameras, one robot:** feed every camera's guesses to your pose estimator with `addVisionMeasurement`, each with its own timestamp and trust, and get an alert when a camera drops out.
* **Ready to run:** [example robots](https://yall.yassrobotics.com/documentation/example-robots), including YAGSL swerve drives on Commands v2 and v3, run in simulation.
* **Nothing hidden:** you can still reach each camera maker's own library.

<table data-view="cards"><thead><tr><th></th><th></th><th></th><th data-hidden data-card-target data-type="content-ref"></th></tr></thead><tbody><tr><td><h4><i class="fa-book" style="color:$primary;">:book:</i></h4></td><td><strong>Documentation</strong></td><td>Tutorials, how-to guides, tuning, and explanations for using YALL on your robot.</td><td><a href="https://app.gitbook.com/o/MwECAyhaWCMK5V9K79gd/s/xvbH7hsvI1wbJLmWKbYA/">Documentation</a></td></tr><tr><td><h4><i class="fa-terminal" style="color:$primary;">:terminal:</i></h4></td><td><strong>API Reference</strong></td><td>Every class, field, and method, organized by package.</td><td><a href="https://app.gitbook.com/o/MwECAyhaWCMK5V9K79gd/s/SeN5mmDroa8PGOxzfk2Q/">API Reference</a></td></tr><tr><td><h4><i class="fa-github" style="color:$primary;">:github:</i></h4></td><td><strong>Source</strong></td><td>Source code, issues, and releases.</td><td><a href="https://github.com/Yet-Another-Software-Suite/YALL">https://github.com/Yet-Another-Software-Suite/YALL</a></td></tr></tbody></table>

## Install

YALL works with WPILib 2027. Add these vendordeps (libraries) in WPILib VS Code with **WPILib: Manage Vendor Libraries**:

1. YALL: `https://cdn.yassrobotics.com/yall.json`
2. PhotonLib, which YALL simulates with.
3. WPILib's **CameraServer** and **AprilTag**, which come with WPILib.
4. Your cameras' own libraries: LimelightLib 2 for Limelights, SynapseLib for Synapse, QuestNavLib for a QuestNav headset.

The Documentation section's **How do I install YALL?** page walks through each one.

## Quick example

One camera, in `Robot.java`. This works the same with Commands v2 (`TimedRobot`) and Commands v3 (`OpModeRobot`):

```java
private final VisionCamera camera =
    new LimelightWrapper(  // or PhotonVisionWrapper / SynapseWrapper
        new Limelight("limelight"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.LIMELIGHT_4)    // which camera it is
            .withRobotToCamera(Inches.of(12), Inches.zero(), Inches.of(10),
                               Degrees.zero(), Degrees.of(-15), Degrees.zero()) // where it sits
            .withPoseEstimationMode(PoseEstimationMode.HEADING_ASSISTED)); // MegaTag2

@Override
public void robotPeriodic() {
  camera.setRobotOrientation(poseEstimator.getEstimatedPosition().getRotation());
  camera.update();
  camera.addVisionMeasurements(poseEstimator);
}

@Override
public void simulationPeriodic() {
  VisionSim.getDefault().update(simulatedTruePose);
}
```

## Part of Yet Another Software Suite

YALL is one of several FRC libraries from **Yet Another Software Suite**, alongside [YAGSL](https://github.com/Yet-Another-Software-Suite/YAGSL) (swerve drive) and [YAMS](https://github.com/Yet-Another-Software-Suite/YAMS) (mechanisms).
