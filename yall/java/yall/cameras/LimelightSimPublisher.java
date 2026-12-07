package yall.cameras;

import java.io.ByteArrayOutputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.RawPublisher;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringPublisher;
import yall.PoseEstimationMode;
import yall.filter.VisionPoseFilter;
import yall.results.VisionPoseEstimate;

/**
 * Publishes a simulated Limelight's frames to the Limelight's NetworkTables table, as a real
 * Limelight would: the {@code results_msgpack} frame that LimelightLib 2 reads, the {@code json}
 * dump, and every classic entry ({@code tv}, {@code tx}, {@code botpose_wpiblue}, {@code
 * rawfiducials}, {@code t2d}, {@code hb} and the rest). Code that reads the Limelight directly, and
 * dashboards, then work in simulation as they do on the robot.
 *
 * <p>The frames come from PhotonVision's camera simulation. MegaTag1 is PhotonVision's multi-tag
 * (or lowest-ambiguity) estimate, and MegaTag2 is its heading-assisted estimate, which needs the
 * robot's heading. All 3D data is NWU (x forward, y left, z up) in every space, as LimelightLib 2
 * documents. tx is positive right and ty positive up, as on a real Limelight.
 */
final class LimelightSimPublisher {

  /** Protocol version of the {@code results_msgpack} frames, LimelightLib 2's supported one. */
  static final int PROTOCOL_VERSION = 1;

  private static final double[] NO_POSE = new double[6];

  private final NetworkTable table;
  private final RawPublisher resultsMsgpack;
  private final IntegerPublisher protocolVersion;
  private final StringPublisher json;
  private final DoublePublisher tv;
  private final DoublePublisher tx;
  private final DoublePublisher ty;
  private final DoublePublisher txnc;
  private final DoublePublisher tync;
  private final DoublePublisher ta;
  private final DoublePublisher tid;
  private final DoublePublisher tl;
  private final DoublePublisher cl;
  private final DoublePublisher hb;
  private final DoublePublisher getpipe;
  private final StringPublisher getpipetype;
  private final StringPublisher tcclass;
  private final StringPublisher tdclass;
  private final DoubleArrayPublisher t2d;
  private final DoubleArrayPublisher tc;
  private final DoubleArrayPublisher hw;
  private final DoubleArrayPublisher crosshairs;
  private final DoubleArrayPublisher tcornxy;
  private final DoubleArrayPublisher rawtargets;
  private final DoubleArrayPublisher rawfiducials;
  private final DoubleArrayPublisher rawdetections;
  private final StringArrayPublisher rawbarcodes;
  private final DoubleArrayPublisher llpython;
  private final DoubleArrayPublisher botpose;
  private final DoubleArrayPublisher botposeWpiBlue;
  private final DoubleArrayPublisher botposeWpiRed;
  private final DoubleArrayPublisher botposeOrb;
  private final DoubleArrayPublisher botposeOrbWpiBlue;
  private final DoubleArrayPublisher botposeOrbWpiRed;
  private final DoubleArrayPublisher cameraPoseTargetSpace;
  private final DoubleArrayPublisher targetPoseCameraSpace;
  private final DoubleArrayPublisher targetPoseRobotSpace;
  private final DoubleArrayPublisher botPoseTargetSpace;
  private final DoubleArrayPublisher cameraPoseRobotSpace;
  private final DoubleArrayPublisher stddevs;
  private final DoubleArrayPublisher imu;
  private final DoubleArraySubscriber robotOrientationSet;

  private long heartbeat;

  /**
   * Publishes to a Limelight's table.
   *
   * @param limelightName The Limelight's NetworkTables name, such as {@code limelight}.
   */
  LimelightSimPublisher(String limelightName) {
    table = NetworkTableInstance.getDefault().getTable(limelightName);
    resultsMsgpack = table.getRawTopic("results_msgpack").publish("msgpack");
    protocolVersion = table.getIntegerTopic("protover").publish();
    protocolVersion.set(PROTOCOL_VERSION);
    json = table.getStringTopic("json").publish();
    tv = doublePublisher("tv");
    tx = doublePublisher("tx");
    ty = doublePublisher("ty");
    txnc = doublePublisher("txnc");
    tync = doublePublisher("tync");
    ta = doublePublisher("ta");
    tid = doublePublisher("tid");
    tl = doublePublisher("tl");
    cl = doublePublisher("cl");
    hb = doublePublisher("hb");
    getpipe = doublePublisher("getpipe");
    getpipetype = table.getStringTopic("getpipetype").publish();
    tcclass = table.getStringTopic("tcclass").publish();
    tdclass = table.getStringTopic("tdclass").publish();
    t2d = arrayPublisher("t2d");
    tc = arrayPublisher("tc");
    hw = arrayPublisher("hw");
    crosshairs = arrayPublisher("crosshairs");
    tcornxy = arrayPublisher("tcornxy");
    rawtargets = arrayPublisher("rawtargets");
    rawfiducials = arrayPublisher("rawfiducials");
    rawdetections = arrayPublisher("rawdetections");
    rawbarcodes = table.getStringArrayTopic("rawbarcodes").publish();
    llpython = arrayPublisher("llpython");
    botpose = arrayPublisher("botpose");
    botposeWpiBlue = arrayPublisher("botpose_wpiblue");
    botposeWpiRed = arrayPublisher("botpose_wpired");
    botposeOrb = arrayPublisher("botpose_orb");
    botposeOrbWpiBlue = arrayPublisher("botpose_orb_wpiblue");
    botposeOrbWpiRed = arrayPublisher("botpose_orb_wpired");
    cameraPoseTargetSpace = arrayPublisher("camerapose_targetspace");
    targetPoseCameraSpace = arrayPublisher("targetpose_cameraspace");
    targetPoseRobotSpace = arrayPublisher("targetpose_robotspace");
    botPoseTargetSpace = arrayPublisher("botpose_targetspace");
    cameraPoseRobotSpace = arrayPublisher("camerapose_robotspace");
    stddevs = arrayPublisher("stddevs");
    imu = arrayPublisher("imu");
    robotOrientationSet =
        table.getDoubleArrayTopic("robot_orientation_set").subscribe(new double[0]);
  }

  private DoublePublisher doublePublisher(String key) {
    return table.getDoubleTopic(key).publish();
  }

  private DoubleArrayPublisher arrayPublisher(String key) {
    return table.getDoubleArrayTopic(key).publish();
  }

  /**
   * Publishes one simulated frame.
   *
   * @param cameraName Name of the camera, for the pose estimates.
   * @param result The simulated frame.
   * @param poseEstimator PhotonVision's pose estimator for the simulated camera.
   * @param robotToCamera Where the camera is on the robot.
   * @param field The field, for the red-origin and field-centered poses.
   * @param poseFilter Gives the published standard deviations.
   * @param pipelineIndex The camera's pipeline index.
   */
  void publish(
      String cameraName,
      PhotonPipelineResult result,
      PhotonPoseEstimator poseEstimator,
      Transform3d robotToCamera,
      Field field,
      VisionPoseFilter poseFilter,
      int pipelineIndex) {
    heartbeat++;
    var frame =
        new Frame(
            cameraName,
            result,
            poseEstimator,
            robotToCamera,
            field,
            poseFilter,
            pipelineIndex,
            heartbeat);
    // A real Limelight's frame reaches the robot at capture time plus latency; LimelightLib takes
    // the latency back off to find the capture time.
    // NetworkTables time is in nanoseconds, the time base PhotonVision stamps its frames in.
    long receiveTime = result.metadata.getPublishTimestampNanos();
    publishClassic(frame, receiveTime);
    Map<String, Object> dump = frame.resultsDump();
    json.set(Json.write(dump), receiveTime);
    resultsMsgpack.set(MsgPack.write(dump), receiveTime);
  }

  private void publishClassic(Frame f, long time) {
    PhotonTrackedTarget primary = f.primary;
    boolean valid = primary != null;
    tv.set(valid ? 1 : 0, time);
    tx.set(valid ? primary.getYaw() : 0, time);
    ty.set(valid ? primary.getPitch() : 0, time);
    txnc.set(valid ? primary.getYaw() : 0, time);
    tync.set(valid ? primary.getPitch() : 0, time);
    ta.set(valid ? primary.getArea() : 0, time);
    tid.set(valid ? primary.getFiducialId() : -1, time);
    tl.set(f.latencyMillis, time);
    cl.set(0, time);
    hb.set(f.heartbeat, time);
    getpipe.set(f.pipelineIndex, time);
    getpipetype.set(f.pipelineType, time);
    tcclass.set("", time);
    tdclass.set(
        valid && primary.getDetectedObjectClassID() >= 0
            ? Integer.toString(primary.getDetectedObjectClassID())
            : "",
        time);

    var extents = valid ? extents(primary.getDetectedCorners()) : new double[4];
    t2d.set(
        new double[] {
          valid ? 1 : 0,
          f.result.getTargets().size(),
          f.latencyMillis,
          0,
          valid ? primary.getYaw() : 0,
          valid ? primary.getPitch() : 0,
          valid ? primary.getYaw() : 0,
          valid ? primary.getPitch() : 0,
          valid ? primary.getArea() : 0,
          valid ? primary.getFiducialId() : -1,
          valid ? primary.getDetectedObjectClassID() : -1,
          -1,
          extents[0],
          extents[1],
          extents[2],
          extents[3],
          valid ? primary.getSkew() : 0
        },
        time);
    tc.set(new double[3], time);
    hw.set(new double[] {0, 0, 0, f.fps()}, time);
    crosshairs.set(new double[4], time);
    tcornxy.set(valid ? flatCorners(primary.getDetectedCorners()) : new double[0], time);

    var rawTargets = new ArrayList<Double>();
    var rawFiducials = new ArrayList<Double>();
    var rawDetections = new ArrayList<Double>();
    for (PhotonTrackedTarget target : f.result.getTargets()) {
      rawTargets.add(target.getYaw());
      rawTargets.add(target.getPitch());
      rawTargets.add(target.getArea());
      if (target.getFiducialId() >= 0) {
        Transform3d cameraToTag = target.getBestCameraToTarget();
        rawFiducials.add((double) target.getFiducialId());
        rawFiducials.add(target.getYaw());
        rawFiducials.add(target.getPitch());
        rawFiducials.add(target.getArea());
        rawFiducials.add(cameraToTag.getTranslation().getNorm());
        rawFiducials.add(f.robotToCamera.plus(cameraToTag).getTranslation().getNorm());
        rawFiducials.add(Math.max(0, target.getPoseAmbiguity()));
      }
      if (target.getDetectedObjectClassID() >= 0) {
        rawDetections.add((double) target.getDetectedObjectClassID());
        rawDetections.add(target.getYaw());
        rawDetections.add(target.getPitch());
        rawDetections.add(target.getArea());
        double[] corners = flatCorners(target.getDetectedCorners());
        for (int i = 0; i < 8; i++) {
          rawDetections.add(i < corners.length ? corners[i] : 0);
        }
      }
    }
    rawtargets.set(toArray(rawTargets), time);
    rawfiducials.set(toArray(rawFiducials), time);
    rawdetections.set(toArray(rawDetections), time);
    rawbarcodes.set(new String[0], time);
    llpython.set(new double[0], time);

    double[] fiducialTail = toArray(rawFiducials);
    botpose.set(f.botposeArray(f.centered(f.mt1), fiducialTail), time);
    botposeWpiBlue.set(f.botposeArray(f.mt1.map(VisionPoseEstimate::pose), fiducialTail), time);
    botposeWpiRed.set(f.botposeArray(f.red(f.mt1), fiducialTail), time);
    botposeOrb.set(f.botposeArray(f.centered(f.mt2), fiducialTail), time);
    botposeOrbWpiBlue.set(f.botposeArray(f.mt2.map(VisionPoseEstimate::pose), fiducialTail), time);
    botposeOrbWpiRed.set(f.botposeArray(f.red(f.mt2), fiducialTail), time);

    Optional<PhotonTrackedTarget> primaryTag = f.primaryTag();
    if (primaryTag.isPresent()) {
      Transform3d cameraToTag = primaryTag.get().getBestCameraToTarget();
      Transform3d robotToTag = f.robotToCamera.plus(cameraToTag);
      targetPoseCameraSpace.set(poseArray(cameraToTag), time);
      cameraPoseTargetSpace.set(poseArray(cameraToTag.inverse()), time);
      targetPoseRobotSpace.set(poseArray(robotToTag), time);
      botPoseTargetSpace.set(poseArray(robotToTag.inverse()), time);
    } else {
      targetPoseCameraSpace.set(NO_POSE, time);
      cameraPoseTargetSpace.set(NO_POSE, time);
      targetPoseRobotSpace.set(NO_POSE, time);
      botPoseTargetSpace.set(NO_POSE, time);
    }
    cameraPoseRobotSpace.set(poseArray(f.robotToCamera), time);
    double[] mt1StdDevs = f.stdDevs(f.mt1);
    double[] mt2StdDevs = f.stdDevs(f.mt2);
    double[] both = new double[12];
    System.arraycopy(mt1StdDevs, 0, both, 0, 6);
    System.arraycopy(mt2StdDevs, 0, both, 6, 6);
    stddevs.set(both, time);

    // The robot's orientation, as the robot code sent it with robot_orientation_set:
    // [yaw, yawrate, pitch, pitchrate, roll, rollrate].
    double[] orientation = robotOrientationSet.get();
    double yaw = orientation.length > 0 ? orientation[0] : 0;
    double yawRate = orientation.length > 1 ? orientation[1] : 0;
    double pitch = orientation.length > 2 ? orientation[2] : 0;
    double pitchRate = orientation.length > 3 ? orientation[3] : 0;
    double roll = orientation.length > 4 ? orientation[4] : 0;
    double rollRate = orientation.length > 5 ? orientation[5] : 0;
    imu.set(new double[] {yaw, roll, pitch, yaw, rollRate, pitchRate, yawRate, 0, 0, 0}, time);
  }

  /** Releases the publishers, for tests. */
  void close() {
    resultsMsgpack.close();
    protocolVersion.close();
    json.close();
    for (var publisher :
        List.of(
            tv, tx, ty, txnc, tync, ta, tid, tl, cl, hb, getpipe, t2d, tc, hw, crosshairs, tcornxy,
            rawtargets, rawfiducials, rawdetections, llpython, botpose, botposeWpiBlue,
            botposeWpiRed, botposeOrb, botposeOrbWpiBlue, botposeOrbWpiRed, cameraPoseTargetSpace,
            targetPoseCameraSpace, targetPoseRobotSpace, botPoseTargetSpace, cameraPoseRobotSpace,
            stddevs, imu)) {
      publisher.close();
    }
    getpipetype.close();
    tcclass.close();
    tdclass.close();
    rawbarcodes.close();
    robotOrientationSet.close();
  }

  /** Everything about one frame that the published values share. */
  private static final class Frame {
    final PhotonPipelineResult result;
    final Transform3d robotToCamera;
    final Field field;
    final VisionPoseFilter poseFilter;
    final int pipelineIndex;
    final long heartbeat;
    final double latencyMillis;
    final String pipelineType;
    final PhotonTrackedTarget primary;
    final Optional<VisionPoseEstimate> mt1;
    final Optional<VisionPoseEstimate> mt2;

    Frame(
        String cameraName,
        PhotonPipelineResult result,
        PhotonPoseEstimator poseEstimator,
        Transform3d robotToCamera,
        Field field,
        VisionPoseFilter poseFilter,
        int pipelineIndex,
        long heartbeat) {
      this.result = result;
      this.robotToCamera = robotToCamera;
      this.field = field;
      this.poseFilter = poseFilter;
      this.pipelineIndex = pipelineIndex;
      this.heartbeat = heartbeat;
      latencyMillis = result.metadata.getLatencyMillis();
      primary = result.hasTargets() ? result.getTargets().get(0) : null;
      boolean detector =
          result.getTargets().stream().anyMatch(t -> t.getDetectedObjectClassID() >= 0);
      pipelineType = detector ? "pipe_detector" : "pipe_fiducial";
      mt1 =
          PhotonVisionFrames.estimatePose(
              cameraName, result, poseEstimator, PoseEstimationMode.TAGS_ONLY);
      // A MegaTag2 pose needs the robot's heading. Without it, PhotonVision falls back to its
      // multi-tag estimate, which is not a MegaTag2 pose, so none is published.
      mt2 =
          PhotonVisionFrames.estimatePose(
                  cameraName, result, poseEstimator, PoseEstimationMode.HEADING_ASSISTED)
              .filter(VisionPoseEstimate::headingAssisted);
    }

    double fps() {
      return latencyMillis > 0 ? 1000.0 / latencyMillis : 0;
    }

    Optional<PhotonTrackedTarget> primaryTag() {
      return result.getTargets().stream().filter(t -> t.getFiducialId() >= 0).findFirst();
    }

    List<PhotonTrackedTarget> tags() {
      return result.getTargets().stream().filter(t -> t.getFiducialId() >= 0).toList();
    }

    Optional<Pose3d> red(Optional<VisionPoseEstimate> estimate) {
      return estimate.map(
          e -> {
            Pose3d pose = e.pose();
            Rotation3d rotation = pose.getRotation();
            return new Pose3d(
                field.getFieldLength() - pose.getX(),
                field.getFieldWidth() - pose.getY(),
                pose.getZ(),
                new Rotation3d(rotation.getX(), rotation.getY(), rotation.getZ() + Math.PI));
          });
    }

    Optional<Pose3d> centered(Optional<VisionPoseEstimate> estimate) {
      return estimate.map(
          e ->
              new Pose3d(
                  e.pose().getX() - field.getFieldLength() / 2,
                  e.pose().getY() - field.getFieldWidth() / 2,
                  e.pose().getZ(),
                  e.pose().getRotation()));
    }

    double[] botposeArray(Optional<Pose3d> pose, double[] fiducialTail) {
      Pose3d p = pose.orElse(null);
      var out = new double[11 + (p != null ? fiducialTail.length : 0)];
      if (p == null) {
        return out;
      }
      System.arraycopy(poseArray(p), 0, out, 0, 6);
      out[6] = latencyMillis;
      out[7] = tagCount();
      out[8] = tagSpan();
      out[9] = averageTagDistance();
      out[10] = averageTagArea();
      System.arraycopy(fiducialTail, 0, out, 11, fiducialTail.length);
      return out;
    }

    int tagCount() {
      return tags().size();
    }

    double tagSpan() {
      var poses = new ArrayList<Pose3d>();
      for (PhotonTrackedTarget tag : tags()) {
        field.getTagPose(tag.getFiducialId()).ifPresent(poses::add);
      }
      double span = 0;
      for (int i = 0; i < poses.size(); i++) {
        for (int j = i + 1; j < poses.size(); j++) {
          span =
              Math.max(
                  span, poses.get(i).getTranslation().getDistance(poses.get(j).getTranslation()));
        }
      }
      return span;
    }

    double averageTagDistance() {
      return tags().stream()
          .mapToDouble(t -> t.getBestCameraToTarget().getTranslation().getNorm())
          .average()
          .orElse(0);
    }

    double averageTagArea() {
      return tags().stream().mapToDouble(PhotonTrackedTarget::getArea).average().orElse(0);
    }

    /** [x, y, z, roll, pitch, yaw] standard deviations in meters and degrees. */
    double[] stdDevs(Optional<VisionPoseEstimate> estimate) {
      if (estimate.isEmpty()) {
        return new double[6];
      }
      var weighed = poseFilter.applyStdDevs(estimate.get()).stdDevs();
      if (weighed == null) {
        return new double[6];
      }
      return new double[] {
        weighed.get(0, 0), weighed.get(1, 0), 0, 0, 0, Math.toDegrees(weighed.get(2, 0))
      };
    }

    /** The frame as a Limelight results dump, the map both {@code json} and msgpack carry. */
    Map<String, Object> resultsDump() {
      var dump = new LinkedHashMap<String, Object>();
      boolean valid = primary != null;
      double captureMillis = result.getTimestampSeconds() * 1000.0;
      dump.put("v", valid ? 1 : 0);
      dump.put("ts", captureMillis);
      dump.put("ts_us", (long) (captureMillis * 1000));
      dump.put("ts_nt", result.metadata.getPublishTimestampNanos() / 1000);
      dump.put("ts_sys", System.currentTimeMillis() * 1000);
      dump.put("fidx", result.metadata.getSequenceID());
      dump.put("tl", latencyMillis);
      dump.put("cl", 0.0);
      dump.put("pID", (double) pipelineIndex);
      dump.put("pTYPE", pipelineType);
      dump.put("tx", valid ? primary.getYaw() : 0.0);
      dump.put("ty", valid ? primary.getPitch() : 0.0);
      dump.put("txnc", valid ? primary.getYaw() : 0.0);
      dump.put("tync", valid ? primary.getPitch() : 0.0);
      dump.put("ta", valid ? primary.getArea() : 0.0);
      dump.put(
          "tdist", valid ? primary.getBestCameraToTarget().getTranslation().getNorm() : 0.0);
      dump.put("botpose", poseArray(centered(mt1)));
      dump.put("botpose_wpiblue", poseArray(mt1.map(VisionPoseEstimate::pose)));
      dump.put("botpose_wpired", poseArray(red(mt1)));
      dump.put("botpose_orb", poseArray(centered(mt2)));
      dump.put("botpose_orb_wpiblue", poseArray(mt2.map(VisionPoseEstimate::pose)));
      dump.put("botpose_orb_wpired", poseArray(red(mt2)));
      dump.put("botpose_tagcount", (long) (mt1.isPresent() ? tagCount() : 0));
      dump.put("botpose_span", mt1.isPresent() ? tagSpan() : 0.0);
      dump.put("botpose_avgdist", mt1.isPresent() ? averageTagDistance() : 0.0);
      dump.put("botpose_avgarea", mt1.isPresent() ? averageTagArea() : 0.0);
      dump.put("stdev_mt1", stdDevs(mt1));
      dump.put("stdev_mt2", stdDevs(mt2));
      dump.put("t6c_rs", poseArray(robotToCamera));

      var fiducials = new ArrayList<Object>();
      var detections = new ArrayList<Object>();
      for (PhotonTrackedTarget target : result.getTargets()) {
        if (target.getFiducialId() >= 0) {
          fiducials.add(fiducialDump(target));
        } else if (target.getDetectedObjectClassID() >= 0) {
          var detection = commonTargetDump(target);
          detection.put("classID", (long) target.getDetectedObjectClassID());
          detection.put("class", Integer.toString(target.getDetectedObjectClassID()));
          detection.put("conf", (double) target.getDetectedObjectConfidence());
          detections.add(detection);
        }
      }
      dump.put("Fiducial", fiducials);
      dump.put("Detector", detections);
      dump.put("Retro", List.of());
      dump.put("Classifier", List.of());
      dump.put("Barcode", List.of());
      dump.put("PythonOut", new double[0]);
      return dump;
    }

    private Map<String, Object> fiducialDump(PhotonTrackedTarget tag) {
      var dump = commonTargetDump(tag);
      Transform3d cameraToTag = tag.getBestCameraToTarget();
      Transform3d robotToTag = robotToCamera.plus(cameraToTag);
      Optional<Pose3d> tagPose = field.getTagPose(tag.getFiducialId());
      dump.put("fID", (long) tag.getFiducialId());
      dump.put("fam", "36h11");
      dump.put("skew", new double[] {tag.getSkew()});
      dump.put("ambig", Math.max(0, tag.getPoseAmbiguity()));
      dump.put("fielded", tagPose.isPresent() ? 1 : 0);
      dump.put("t6c_ts", poseArray(cameraToTag.inverse()));
      dump.put("t6t_cs", poseArray(cameraToTag));
      dump.put("t6t_rs", poseArray(robotToTag));
      dump.put("t6r_ts", poseArray(robotToTag.inverse()));
      // This tag's own MegaTag1 estimate: the tag's field pose, back through the camera.
      dump.put("t6r_fs", poseArray(tagPose.map(p -> p.transformBy(robotToTag.inverse()))));
      return dump;
    }

    private static Map<String, Object> commonTargetDump(PhotonTrackedTarget target) {
      var dump = new LinkedHashMap<String, Object>();
      dump.put("tx", target.getYaw());
      dump.put("ty", target.getPitch());
      dump.put("tx_nocross", target.getYaw());
      dump.put("ty_nocross", target.getPitch());
      dump.put("ta", target.getArea());
      var corners = new ArrayList<Object>();
      for (TargetCorner corner : target.getDetectedCorners()) {
        corners.add(new double[] {corner.x, corner.y});
      }
      dump.put("pts", corners);
      return dump;
    }
  }

  private static double[] poseArray(Optional<Pose3d> pose) {
    return pose.map(LimelightSimPublisher::poseArray).orElse(NO_POSE);
  }

  private static double[] poseArray(Pose3d pose) {
    return poseArray(pose.getX(), pose.getY(), pose.getZ(), pose.getRotation());
  }

  private static double[] poseArray(Transform3d transform) {
    return poseArray(
        transform.getX(), transform.getY(), transform.getZ(), transform.getRotation());
  }

  private static double[] poseArray(double x, double y, double z, Rotation3d rotation) {
    return new double[] {
      x,
      y,
      z,
      Math.toDegrees(rotation.getX()),
      Math.toDegrees(rotation.getY()),
      Math.toDegrees(rotation.getZ())
    };
  }

  /** Long side, short side, horizontal extent and vertical extent of a target, in pixels. */
  private static double[] extents(List<TargetCorner> corners) {
    if (corners.isEmpty()) {
      return new double[4];
    }
    double minX = Double.POSITIVE_INFINITY;
    double maxX = Double.NEGATIVE_INFINITY;
    double minY = Double.POSITIVE_INFINITY;
    double maxY = Double.NEGATIVE_INFINITY;
    for (TargetCorner corner : corners) {
      minX = Math.min(minX, corner.x);
      maxX = Math.max(maxX, corner.x);
      minY = Math.min(minY, corner.y);
      maxY = Math.max(maxY, corner.y);
    }
    double width = maxX - minX;
    double height = maxY - minY;
    return new double[] {Math.max(width, height), Math.min(width, height), width, height};
  }

  private static double[] flatCorners(List<TargetCorner> corners) {
    var out = new double[corners.size() * 2];
    for (int i = 0; i < corners.size(); i++) {
      out[2 * i] = corners.get(i).x;
      out[2 * i + 1] = corners.get(i).y;
    }
    return out;
  }

  private static double[] toArray(List<Double> values) {
    var out = new double[values.size()];
    for (int i = 0; i < out.length; i++) {
      out[i] = values.get(i);
    }
    return out;
  }

  /** Writes the MessagePack subset a Limelight results dump uses. */
  static final class MsgPack {
    private MsgPack() {}

    static byte[] write(Object value) {
      var out = new ByteArrayOutputStream();
      writeValue(out, value);
      return out.toByteArray();
    }

    private static void writeValue(ByteArrayOutputStream out, Object value) {
      if (value == null) {
        out.write(0xC0);
      } else if (value instanceof Boolean b) {
        out.write(b ? 0xC3 : 0xC2);
      } else if (value instanceof Integer || value instanceof Long) {
        writeLong(out, ((Number) value).longValue());
      } else if (value instanceof Number n) {
        out.write(0xCB);
        writeBigEndian(out, Double.doubleToLongBits(n.doubleValue()), 8);
      } else if (value instanceof String s) {
        byte[] bytes = s.getBytes(StandardCharsets.UTF_8);
        if (bytes.length < 32) {
          out.write(0xA0 | bytes.length);
        } else {
          out.write(0xDB);
          writeBigEndian(out, bytes.length, 4);
        }
        out.writeBytes(bytes);
      } else if (value instanceof double[] array) {
        writeArrayHeader(out, array.length);
        for (double d : array) {
          writeValue(out, d);
        }
      } else if (value instanceof List<?> list) {
        writeArrayHeader(out, list.size());
        for (Object item : list) {
          writeValue(out, item);
        }
      } else if (value instanceof Map<?, ?> map) {
        if (map.size() < 16) {
          out.write(0x80 | map.size());
        } else {
          out.write(0xDF);
          writeBigEndian(out, map.size(), 4);
        }
        for (var entry : map.entrySet()) {
          writeValue(out, entry.getKey().toString());
          writeValue(out, entry.getValue());
        }
      } else {
        throw new IllegalArgumentException("Can't write " + value.getClass() + " as MessagePack");
      }
    }

    private static void writeArrayHeader(ByteArrayOutputStream out, int size) {
      if (size < 16) {
        out.write(0x90 | size);
      } else {
        out.write(0xDD);
        writeBigEndian(out, size, 4);
      }
    }

    private static void writeLong(ByteArrayOutputStream out, long value) {
      if (value >= 0 && value <= 0x7F) {
        out.write((int) value);
      } else if (value < 0 && value >= -32) {
        out.write((int) (value & 0xFF));
      } else {
        out.write(0xD3);
        writeBigEndian(out, value, 8);
      }
    }

    private static void writeBigEndian(ByteArrayOutputStream out, long value, int bytes) {
      for (int i = bytes - 1; i >= 0; i--) {
        out.write((int) (value >>> (8 * i)) & 0xFF);
      }
    }
  }

  /** Writes a results dump as JSON, as the {@code json} entry carries it. */
  static final class Json {
    private Json() {}

    static String write(Object value) {
      var out = new StringBuilder();
      writeValue(out, value);
      return out.toString();
    }

    private static void writeValue(StringBuilder out, Object value) {
      if (value == null) {
        out.append("null");
      } else if (value instanceof Integer || value instanceof Long) {
        out.append(value);
      } else if (value instanceof Number n) {
        double d = n.doubleValue();
        out.append(Double.isFinite(d) ? Double.toString(d) : "0");
      } else if (value instanceof Boolean b) {
        out.append(b);
      } else if (value instanceof String s) {
        out.append('"');
        for (char c : s.toCharArray()) {
          if (c == '"' || c == '\\') {
            out.append('\\').append(c);
          } else if (c < 0x20) {
            out.append(String.format("\\u%04x", (int) c));
          } else {
            out.append(c);
          }
        }
        out.append('"');
      } else if (value instanceof double[] array) {
        out.append('[');
        for (int i = 0; i < array.length; i++) {
          if (i > 0) {
            out.append(',');
          }
          writeValue(out, array[i]);
        }
        out.append(']');
      } else if (value instanceof List<?> list) {
        out.append('[');
        for (int i = 0; i < list.size(); i++) {
          if (i > 0) {
            out.append(',');
          }
          writeValue(out, list.get(i));
        }
        out.append(']');
      } else if (value instanceof Map<?, ?> map) {
        out.append('{');
        boolean first = true;
        for (var entry : map.entrySet()) {
          if (!first) {
            out.append(',');
          }
          first = false;
          writeValue(out, entry.getKey().toString());
          out.append(':');
          writeValue(out, entry.getValue());
        }
        out.append('}');
      } else {
        throw new IllegalArgumentException("Can't write " + value.getClass() + " as JSON");
      }
    }
  }
}
