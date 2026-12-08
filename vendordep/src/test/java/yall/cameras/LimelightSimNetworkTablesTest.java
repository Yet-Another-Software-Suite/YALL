package yall.cameras;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PoseEstimateType;
import com.limelightvision.Status;
import io.avaje.jsonb.Jsonb;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.SimHooks;
import yall.PoseEstimationMode;
import yall.VisionCameraConfig;
import yall.sim.VisionSim;

/** A simulated Limelight publishes to NetworkTables as a real one would. */
class LimelightSimNetworkTablesTest {

  private static final Field FIELD = Field.loadField(Fields.DEFAULT_FIELD);

  @BeforeAll
  static void setUp() {
    HAL.initialize();
    SimHooks.pauseTiming();
  }

  @AfterAll
  static void tearDown() {
    SimHooks.resumeTiming();
  }

  /** A robot 2 m in front of the first tag on the field, facing it. */
  private static Pose2d facingFirstTag() {
    var tag = FIELD.getTags().get(0).getPose().toPose2d();
    return tag.transformBy(new Transform2d(2, 0, Rotation2d.PI));
  }

  private static LimelightWrapper simulate(String name, Pose2d robot, int loops) {
    var sim = new VisionSim("nt-" + name, FIELD);
    var camera =
        new LimelightWrapper(
            new Limelight(name),
            new VisionCameraConfig()
                .withPoseEstimationMode(PoseEstimationMode.HEADING_ASSISTED)
                .withField(FIELD)
                .withSimulation(sim)
                .withRobotToCamera(new Transform3d(0, 0, 0.5, Rotation3d.ZERO)));
    for (int i = 0; i < loops; i++) {
      SimHooks.stepTiming(0.02);
      sim.update(robot);
      camera.setRobotOrientation(robot.getRotation());
      camera.update();
    }
    return camera;
  }

  @Test
  void limelightLibReadsTheSimulatedFrames() {
    var robot = facingFirstTag();
    int tagId = FIELD.getTags().get(0).getID();
    simulate("limelight-lib", robot, 50);

    // A second Limelight object on the same table, as robot code would make.
    try (var limelight = new Limelight("limelight-lib")) {
      LimelightResults results = limelight.getLatestResults();
      assertEquals(Status.OK, limelight.getStatus());
      assertTrue(limelight.isConnected());
      assertTrue(limelight.hasTarget());
      assertTrue(results.error.isEmpty(), results.error);
      assertEquals("pipe_fiducial", results.pipelineType);
      assertTrue(results.fiducialTargets.length >= 1);
      assertTrue(
          Arrays.stream(results.fiducialTargets)
              .anyMatch(t -> t.fiducialId == tagId && t.fielded),
          "tag " + tagId + " isn't in the frame");

      for (var type : new PoseEstimateType[] {PoseEstimateType.MT1_WPIBLUE, PoseEstimateType.MT2_WPIBLUE}) {
        var estimate = limelight.getPoseEstimate(results, type);
        assertTrue(estimate.isValid(), type + " rejected: flags " + estimate.rejectionFlags);
        double error = estimate.pose.getTranslation().getDistance(robot.getTranslation());
        assertTrue(error < 0.25, type + " is " + error + " m off");
        assertEquals(results.fiducialTargets.length, estimate.rawFiducials.length);
      }
      var red = results.getRobotPose(PoseEstimateType.MT1_WPIRED);
      assertEquals(FIELD.getFieldLength() - robot.getX(), red.getX(), 0.25);
      assertEquals(FIELD.getFieldWidth() - robot.getY(), red.getY(), 0.25);
    }
  }

  @Test
  void classicEntriesMatchTheFrame() {
    var robot = facingFirstTag();
    int tagId = FIELD.getTags().get(0).getID();
    simulate("limelight-classic", robot, 50);

    NetworkTable table = NetworkTableInstance.getDefault().getTable("limelight-classic");
    assertEquals(1, table.getEntry("tv").getDouble(0));
    assertTrue(table.getEntry("tid").getDouble(-1) >= 0);
    assertTrue(table.getEntry("ta").getDouble(0) > 0);
    assertTrue(table.getEntry("hb").getDouble(0) > 0);
    assertEquals("pipe_fiducial", table.getEntry("getpipetype").getString(""));
    var json = (Map<?, ?>) Jsonb.builder().build().type(Object.class)
        .fromJson(table.getEntry("json").getString(""));
    assertEquals(1, ((Number) json.get("v")).intValue());
    assertTrue(((List<?>) json.get("Fiducial")).stream()
        .anyMatch(f -> ((Number) ((Map<?, ?>) f).get("fID")).intValue() == tagId));

    double[] rawFiducials = table.getEntry("rawfiducials").getDoubleArray(new double[0]);
    assertTrue(rawFiducials.length >= 7);
    assertEquals(0, rawFiducials.length % 7);
    int tagCount = rawFiducials.length / 7;
    boolean sawTag = false;
    for (int i = 0; i < tagCount; i++) {
      if (rawFiducials[7 * i] == tagId) {
        sawTag = true;
        double tagHeight = FIELD.getTags().get(0).getPose().getZ();
        assertEquals(
            Math.hypot(2.0, tagHeight), rawFiducials[7 * i + 5], 0.1, "distance to robot");
      }
    }
    assertTrue(sawTag, "tag " + tagId + " isn't in rawfiducials");

    for (String key : new String[] {"botpose_wpiblue", "botpose_orb_wpiblue"}) {
      double[] botpose = table.getEntry(key).getDoubleArray(new double[0]);
      assertEquals(11 + 7 * tagCount, botpose.length, key);
      assertEquals(robot.getX(), botpose[0], 0.25, key);
      assertEquals(robot.getY(), botpose[1], 0.25, key);
      assertEquals(tagCount, botpose[7], key + " tag count");
    }
    double[] botpose = table.getEntry("botpose").getDoubleArray(new double[0]);
    assertEquals(robot.getX() - FIELD.getFieldLength() / 2, botpose[0], 0.25);

    double[] t2d = table.getEntry("t2d").getDoubleArray(new double[0]);
    assertEquals(17, t2d.length);
    assertEquals(1, t2d[0]);
    assertEquals(table.getEntry("tid").getDouble(-1), t2d[9]);

    double[] targetInRobotSpace =
        table.getEntry("targetpose_robotspace").getDoubleArray(new double[0]);
    assertEquals(6, targetInRobotSpace.length);
    assertTrue(targetInRobotSpace[0] > 0, "the primary tag is ahead of the robot");
    double[] cameraInRobotSpace =
        table.getEntry("camerapose_robotspace").getDoubleArray(new double[0]);
    assertEquals(0.5, cameraInRobotSpace[2], 1e-9);
  }

  @Test
  void noTargetClearsTheEntries() {
    // Off the field, facing away from it.
    var robot = new Pose2d(-5, -5, Rotation2d.PI);
    simulate("limelight-empty", robot, 10);

    NetworkTable table = NetworkTableInstance.getDefault().getTable("limelight-empty");
    assertEquals(0, table.getEntry("tv").getDouble(-1));
    assertEquals(-1, table.getEntry("tid").getDouble(0));
    assertEquals(11, table.getEntry("botpose_wpiblue").getDoubleArray(new double[0]).length);
    try (var limelight = new Limelight("limelight-empty")) {
      assertTrue(limelight.isConnected());
      assertTrue(!limelight.hasTarget());
    }
  }
}
