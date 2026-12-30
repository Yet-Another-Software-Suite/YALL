<h1 align="center">YALL</h1>

<p align="center"><b>Yet Another Localization Library</b><br>
Every camera, one API. Know where your robot is on the field.</p>

<p align="center">
  <a href="https://github.com/Yet-Another-Software-Suite/YALL/actions/workflows/ci.yml"><img src="https://github.com/Yet-Another-Software-Suite/YALL/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="https://github.com/Yet-Another-Software-Suite/YALL/releases/latest"><img src="https://img.shields.io/github/v/release/Yet-Another-Software-Suite/YALL?label=release" alt="Latest release"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="License: MIT"></a>
</p>

<p align="center">
  <a href="https://yall.yassrobotics.com/documentation/why-yall"><b>Documentation</b></a> ·
  <a href="https://yall.yassrobotics.com/api-reference"><b>API Reference</b></a> ·
  <a href="https://yet-another-software-suite.github.io/YALL/javadocs/">Javadocs</a> ·
  <a href="examples/">Examples</a> ·
  <a href="MIGRATION.md">Upgrading from 2026</a>
</p>

---

YALL is an open-source vision library for FRC. It reads **PhotonVision**, **Limelight** and **Synapse** cameras and **QuestNav** headsets the same way, and feeds their robot poses to your pose estimator. It runs on WPILib 2027.

## Why YALL?

- **One API for every camera.** Switch cameras, or mix them, without rewriting your vision code.
- **Test without a robot.** Every camera is simulated from its published specs, with the same simulation whatever its vendor.
- **Throws out bad guesses.** A pose filter rejects poses that can't be right, and says how much to trust the rest.
- **Many cameras, one pose.** Every camera's poses go to your pose estimator, each with its own timestamp and trust.
- **Nothing hidden.** Each camera maker's own library is still there when you need it.

## Get started

1. **Create a WPILib 2027 project.**
2. **Install the vendordeps.** In VS Code, run **WPILib: Manage Vendor Libraries** and add:
   - YALL: `https://cdn.yassrobotics.com/yall.json`
   - PhotonLib, which YALL simulates with
   - WPILib's **CameraServer** and **AprilTag**, which come with WPILib
   - your cameras' own libraries: LimelightLib 2, SynapseLib or QuestNavLib
3. **Add a camera** to `Robot.java`, as below.

[How do I install YALL?](https://yall.yassrobotics.com/documentation/how-to-guides/how-do-i-install-yall) has every URL, and [Basic Setup](https://yall.yassrobotics.com/documentation/tutorials/basic-setup) walks through your first camera.

## What it looks like

One camera, in `Robot.java`. It works the same with Commands v2 (`TimedRobot`) and Commands v3 (`OpModeRobot`):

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

## Example robots

[`examples/`](examples/) has a simulated kitbot with one camera from each vendor, and YAGSL swerve robots on Commands v2 and v3 with a PhotonVision camera and a MegaTag2 Limelight. All of them run in simulation. See [Example Robots](https://yall.yassrobotics.com/documentation/example-robots).

## Learn more

The [documentation](https://yall.yassrobotics.com/documentation/why-yall) covers the rest, a page per topic:

- pose estimation modes and the pose filter
- multiple cameras
- [QuestNav](https://yall.yassrobotics.com/documentation/how-to-guides/how-do-i-use-a-questnav-headset)
- object detection
- simulated camera faults
- telemetry
- tuning

## Related projects

- [**YAMS**](https://github.com/Yet-Another-Software-Suite/YAMS): mechanisms, plus swerve and mecanum drives.
- [**YAGSL**](https://github.com/Yet-Another-Software-Suite/YAGSL): builds a YAMS swerve drive from a JSON config.

## Contributing

Pull requests are welcome. Base them on `main`, include tests for new features, and run them with `./gradlew test` in `vendordep/`.

The Javadocs in [`docs/javadocs`](docs/javadocs) update themselves when an API change lands on `main`. To update them yourself, run `./gradlew updateDocsJavadocs` in `vendordep/`.

## Thanks

To the PhotonVision project, whose simulation YALL uses for every camera, and to FRC Team 9738 for the original YALL Python port and the Limelight raycast visualization.

## License

YALL is licensed under the [MIT License](LICENSE).
