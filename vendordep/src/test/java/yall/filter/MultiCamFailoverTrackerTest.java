package yall.filter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import java.util.SplittableRandom;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.estimator.DifferentialDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.linalg.VecBuilder;
import yall.filter.MultiCamFailoverTracker.CameraState;
import yall.filter.MultiCamFailoverTracker.StateTransition;
import yall.results.VisionPoseEstimate;

class MultiCamFailoverTrackerTest {

  private static final double DT_50HZ = 0.02;

  @BeforeAll
  static void initHal() {
    HAL.initialize();
  }

  @AfterAll
  static void shutdownHal() {
    HAL.shutdown();
  }

  private static VisionPoseEstimate weightedEstimate(
      String cameraName, double x, double y, double yawRad, double timestampSeconds) {
    return new VisionPoseEstimate(
        cameraName,
        new Pose3d(x, y, 0.0, new Rotation3d(0.0, 0.0, yawRad)),
        timestampSeconds,
        List.of(1, 2),
        2.0,
        0.02,
        false,
        VecBuilder.fill(0.15, 0.15, 0.25));
  }

  @Test
  void defaultsUseOnePointFiveSecondTimeoutAndInitializeAwaitingFirstFrame() {
    MultiCamFailoverTracker tracker = new MultiCamFailoverTracker("front", "left", "rear");

    assertEquals(1.5, tracker.getDisconnectTimeoutSeconds(), 1e-9);
    assertEquals(1.5, tracker.getDisconnectTimeout().in(Seconds), 1e-9);
    assertEquals(3, tracker.getCameraCount());
    assertEquals(List.of("front", "left", "rear"), tracker.getCameraNames());
    assertEquals(0, tracker.indexOfCamera("front"));
    assertEquals(1, tracker.indexOfCamera("left"));
    assertEquals(2, tracker.indexOfCamera("rear"));
    assertEquals(-1, tracker.indexOfCamera("unknown"));
    assertEquals(-1, tracker.indexOfCamera(null));

    for (String cam : tracker.getCameraNames()) {
      assertEquals(CameraState.AWAITING_FIRST_FRAME, tracker.getState(cam));
      assertFalse(tracker.isOnline(cam));
      assertFalse(tracker.isOffline(cam));
      assertTrue(Double.isNaN(tracker.getLastFrameTimestampSeconds(cam)));
      assertTrue(Double.isNaN(tracker.getFrameAgeSeconds(cam, 10.0)));
    }
    assertEquals(0, tracker.getOnlineCameraCount());
    assertEquals(0, tracker.getOfflineCameraCount());
    assertFalse(tracker.hasSurvivingCamera());
    assertFalse(tracker.isDegradedFailoverActive());
  }

  @Test
  void validatesConstructorAndConfigurationBoundaries() {
    assertThrows(IllegalArgumentException.class, () -> new MultiCamFailoverTracker());
    assertThrows(
        IllegalArgumentException.class,
        () -> new MultiCamFailoverTracker(new String[] {"front", ""}));
    assertThrows(
        IllegalArgumentException.class,
        () -> new MultiCamFailoverTracker(new String[] {"front", "  "}));
    assertThrows(
        IllegalArgumentException.class,
        () -> new MultiCamFailoverTracker(new String[] {"front", null}));
    assertThrows(
        IllegalArgumentException.class,
        () -> new MultiCamFailoverTracker("front", "rear", "front"));
    assertThrows(
        NullPointerException.class,
        () -> new MultiCamFailoverTracker((org.wpilib.units.measure.Time) null, "front"));
    assertThrows(
        IllegalArgumentException.class,
        () -> new MultiCamFailoverTracker(Seconds.of(0.0), "front"));
    assertThrows(
        IllegalArgumentException.class,
        () -> new MultiCamFailoverTracker(Seconds.of(-0.5), "front"));

    MultiCamFailoverTracker tracker = new MultiCamFailoverTracker("front");
    assertThrows(
        IllegalArgumentException.class, () -> tracker.withDisconnectTimeoutSeconds(0.0));
    assertThrows(
        IllegalArgumentException.class, () -> tracker.withDisconnectTimeoutSeconds(Double.NaN));
    assertThrows(
        IllegalArgumentException.class,
        () -> tracker.withDisconnectTimeoutSeconds(Double.POSITIVE_INFINITY));
    assertThrows(
        IllegalArgumentException.class, () -> tracker.recordFrame("missing", 1.0, 1.0));
    assertThrows(
        IndexOutOfBoundsException.class, () -> tracker.recordFrame(1, 1.0, 1.0));
    assertThrows(
        IllegalArgumentException.class, () -> tracker.evaluate(Double.NaN));
  }

  @Test
  void edgeTriggeredTransitionsPrevent50HzLogSpamAcrossDisconnectAndReconnect() {
    List<StateTransition> transitions = new ArrayList<>();
    MultiCamFailoverTracker tracker =
        new MultiCamFailoverTracker("front", "rear").onStateTransition(transitions::add);

    // Boot at t = 10.0s: both cameras start delivering 50 Hz frames.
    assertTrue(tracker.recordFrame("front", 9.99, 10.0));
    assertTrue(tracker.recordFrame("rear", 9.99, 10.0));
    assertEquals(2, transitions.size());
    assertEquals(CameraState.AWAITING_FIRST_FRAME, transitions.get(0).previousState());
    assertEquals(CameraState.ONLINE, transitions.get(0).newState());
    assertFalse(transitions.get(0).isDisconnect());
    assertFalse(transitions.get(0).isReconnect());

    // Run 250 ticks (5 seconds at 50 Hz) with both cameras healthy -> 0 transitions emitted.
    double now = 10.0;
    for (int tick = 1; tick <= 250; tick++) {
      now = 10.0 + tick * DT_50HZ;
      assertTrue(tracker.recordFrame(0, now - 0.015, now));
      assertTrue(tracker.recordFrame(1, now - 0.012, now));
      assertEquals(0, tracker.evaluate(now));
    }
    assertEquals(2, transitions.size());

    // "front" stops sending frames after its frame at t = 14.985s; "rear" continues at 50 Hz.
    double frontLastFrame = tracker.getLastFrameTimestampSeconds("front");
    assertEquals(14.985, frontLastFrame, 1e-9);

    // Advance up to frontLastFrame + 1.5s = 16.485s: still ONLINE at 16.48s, OFFLINE after 16.485s.
    for (int tick = 1; tick <= 200; tick++) {
      now = 15.0 + tick * DT_50HZ;
      assertTrue(tracker.recordFrame("rear", now - 0.01, now));
      int fired = tracker.evaluate(now);
      if (now - frontLastFrame <= 1.5 + 1e-12) {
        assertEquals(0, fired);
        assertTrue(tracker.isOnline("front"));
      } else {
        assertTrue(tracker.isOffline("front"));
      }
      assertTrue(tracker.isOnline("rear"));
    }

    // Even across ~125 ticks spent offline at 50 Hz, "front" emitted EXACTLY ONE disconnect event.
    assertEquals(3, transitions.size());
    StateTransition disconnect = transitions.get(2);
    assertEquals("front", disconnect.cameraName());
    assertEquals(0, disconnect.cameraIndex());
    assertEquals(CameraState.ONLINE, disconnect.previousState());
    assertEquals(CameraState.OFFLINE, disconnect.newState());
    assertTrue(disconnect.isDisconnect());
    assertFalse(disconnect.isReconnect());
    assertEquals(frontLastFrame, disconnect.lastFrameTimestampSeconds(), 1e-9);
    assertEquals(1L, tracker.getDisconnectCount("front"));
    assertEquals(0L, tracker.getReconnectCount("front"));
    assertTrue(tracker.isDegradedFailoverActive());

    // "front" reconnects at t = 20.0s and runs for another 100 ticks at 50 Hz -> EXACTLY ONE
    // reconnect event, zero duplicate spam.
    for (int tick = 0; tick < 100; tick++) {
      now = 20.0 + tick * DT_50HZ;
      assertTrue(tracker.recordFrame("front", now - 0.01, now));
      assertTrue(tracker.recordFrame("rear", now - 0.01, now));
      assertEquals(0, tracker.evaluate(now));
    }
    assertEquals(4, transitions.size());
    StateTransition reconnect = transitions.get(3);
    assertEquals("front", reconnect.cameraName());
    assertEquals(CameraState.OFFLINE, reconnect.previousState());
    assertEquals(CameraState.ONLINE, reconnect.newState());
    assertFalse(reconnect.isDisconnect());
    assertTrue(reconnect.isReconnect());
    assertEquals(1L, tracker.getDisconnectCount("front"));
    assertEquals(1L, tracker.getReconnectCount("front"));
    assertFalse(tracker.isDegradedFailoverActive());
    assertEquals(2, tracker.getOnlineCameraCount());
  }

  @Test
  void cameraThatNeverProducesAFrameTimesOutOnceAfterDisconnectTimeout() {
    List<StateTransition> transitions = new ArrayList<>();
    MultiCamFailoverTracker tracker =
        new MultiCamFailoverTracker(Milliseconds.of(800), "front", "deadCam")
            .onStateTransition(transitions::add);

    tracker.recordFrame("front", 0.0, 0.0);
    assertEquals(1, transitions.size()); // front -> ONLINE
    assertEquals(CameraState.AWAITING_FIRST_FRAME, tracker.getState("deadCam"));

    // At t = 0.79s, deadCam is still within its 0.8s startup grace window.
    tracker.recordFrame("front", 0.78, 0.79);
    assertEquals(0, tracker.evaluate(0.79));
    assertEquals(CameraState.AWAITING_FIRST_FRAME, tracker.getState("deadCam"));

    // At t = 0.81s, deadCam crosses 0.8s -> transitions AWAITING_FIRST_FRAME -> OFFLINE once.
    tracker.recordFrame("front", 0.80, 0.81);
    assertEquals(1, tracker.evaluate(0.81));
    assertEquals(CameraState.OFFLINE, tracker.getState("deadCam"));
    assertEquals(2, transitions.size());
    assertEquals(CameraState.AWAITING_FIRST_FRAME, transitions.get(1).previousState());
    assertEquals(CameraState.OFFLINE, transitions.get(1).newState());
    assertTrue(Double.isNaN(transitions.get(1).lastFrameTimestampSeconds()));

    // Subsequent ticks do not re-fire.
    for (int i = 1; i <= 50; i++) {
      double t = 0.81 + i * DT_50HZ;
      tracker.recordFrame("front", t - 0.01, t);
      assertEquals(0, tracker.evaluate(t));
    }
    assertEquals(2, transitions.size());
  }

  @Test
  void oneOfNCameraDropoutContinuesPoseFusionFromSurvivingCamerasAndRecoversOnReconnect() {
    Pose2d truePose = new Pose2d(4.2, 2.8, Rotation2d.fromDegrees(15.0));
    Pose2d initialWrongPose = new Pose2d(3.0, 1.8, Rotation2d.fromDegrees(15.0));
    DifferentialDrivePoseEstimator poseEstimator =
        new DifferentialDrivePoseEstimator(truePose.getRotation(), 0.0, 0.0, initialWrongPose);

    List<StateTransition> transitions = new ArrayList<>();
    MultiCamFailoverTracker tracker =
        new MultiCamFailoverTracker("camA", "camB", "camC").onStateTransition(transitions::add);

    double now = 1.0;
    // Phase 1 (t = 1.0..2.0s): all 3 cameras online and fusing into PoseEstimator.
    for (int i = 0; i < 50; i++) {
      now = 1.0 + i * DT_50HZ;
      poseEstimator.updateWithTime(now, truePose.getRotation(), 0.0, 0.0);
      List<VisionPoseEstimate> batch =
          List.of(
              weightedEstimate("camA", truePose.getX(), truePose.getY(), truePose.getRotation().getRadians(), now - 0.015),
              weightedEstimate("camB", truePose.getX(), truePose.getY(), truePose.getRotation().getRadians(), now - 0.012),
              weightedEstimate("camC", truePose.getX(), truePose.getY(), truePose.getRotation().getRadians(), now - 0.010));
      int fused = tracker.fuseSurviving(batch, now, poseEstimator);
      assertEquals(3, fused);
    }
    assertEquals(3, tracker.getOnlineCameraCount());
    assertEquals(3, transitions.size()); // 3 initial ONLINE transitions

    // Phase 2 (t = 2.0..5.0s): camB drops silent (and later sends a stale replay packet), while
    // robot shifts to a new true pose (6.0, 3.5) and camA + camC continue fusing seamlessly.
    Pose2d movedTruePose = new Pose2d(6.0, 3.5, Rotation2d.fromDegrees(15.0));
    poseEstimator.resetPosition(
        movedTruePose.getRotation(), 0.0, 0.0, new Pose2d(5.2, 2.9, movedTruePose.getRotation()));

    for (int i = 1; i <= 150; i++) {
      now = 2.0 + i * DT_50HZ;
      poseEstimator.updateWithTime(now, movedTruePose.getRotation(), 0.0, 0.0);

      List<VisionPoseEstimate> batch = new ArrayList<>(3);
      batch.add(
          weightedEstimate(
              "camA",
              movedTruePose.getX(),
              movedTruePose.getY(),
              movedTruePose.getRotation().getRadians(),
              now - 0.014));
      if (i == 100) {
        // At t = 4.0s (well after camB timed out at ~3.488s), inject a stale cached frame from
        // camB with an old timestamp (1.988s) pointing at the OLD wrong pose: must be rejected!
        batch.add(weightedEstimate("camB", 0.0, 0.0, 0.0, 1.988));
      }
      batch.add(
          weightedEstimate(
              "camC",
              movedTruePose.getX(),
              movedTruePose.getY(),
              movedTruePose.getRotation().getRadians(),
              now - 0.010));

      int fused = tracker.fuseSurviving(batch, now, poseEstimator);
      assertEquals(2, fused);
    }

    assertTrue(tracker.isOffline("camB"));
    assertTrue(tracker.isOnline("camA"));
    assertTrue(tracker.isOnline("camC"));
    assertTrue(tracker.isDegradedFailoverActive());
    assertTrue(tracker.hasSurvivingCamera());
    assertEquals(1L, tracker.getDroppedEstimateCount("camB"));
    assertEquals(4, transitions.size()); // +1 disconnect for camB

    double errorDuringFailover =
        poseEstimator
            .getEstimatedPosition()
            .getTranslation()
            .getDistance(movedTruePose.getTranslation());
    assertTrue(
        errorDuringFailover < 0.03,
        "Surviving cameras should converge pose estimator within 3 cm, got "
            + errorDuringFailover);

    // Phase 3 (t = 5.02..6.0s): camB reconnects with fresh frames at a third pose (6.4, 3.7).
    Pose2d recoveryPose = new Pose2d(6.4, 3.7, Rotation2d.fromDegrees(15.0));
    for (int i = 1; i <= 50; i++) {
      now = 5.0 + i * DT_50HZ;
      poseEstimator.updateWithTime(now, recoveryPose.getRotation(), 0.0, 0.0);
      List<VisionPoseEstimate> batch =
          List.of(
              weightedEstimate("camA", recoveryPose.getX(), recoveryPose.getY(), recoveryPose.getRotation().getRadians(), now - 0.015),
              weightedEstimate("camB", recoveryPose.getX(), recoveryPose.getY(), recoveryPose.getRotation().getRadians(), now - 0.012),
              weightedEstimate("camC", recoveryPose.getX(), recoveryPose.getY(), recoveryPose.getRotation().getRadians(), now - 0.010));
      int fused = tracker.fuseSurviving(batch, now, poseEstimator);
      assertEquals(3, fused);
    }

    assertEquals(3, tracker.getOnlineCameraCount());
    assertEquals(0, tracker.getOfflineCameraCount());
    assertFalse(tracker.isDegradedFailoverActive());
    assertEquals(1L, tracker.getDisconnectCount("camB"));
    assertEquals(1L, tracker.getReconnectCount("camB"));
    assertEquals(5, transitions.size()); // +1 reconnect for camB

    double errorAfterRecovery =
        poseEstimator
            .getEstimatedPosition()
            .getTranslation()
            .getDistance(recoveryPose.getTranslation());
    assertTrue(
        errorAfterRecovery < 0.03,
        "All 3 cameras after reconnect should converge within 3 cm, got " + errorAfterRecovery);
  }

  @Test
  void rejectsStaleOutOfOrderFutureAndNonFiniteFramesWithoutFalseReconnect() {
    List<StateTransition> transitions = new ArrayList<>();
    MultiCamFailoverTracker tracker =
        new MultiCamFailoverTracker(Seconds.of(1.5), "front").onStateTransition(transitions::add);

    assertTrue(tracker.recordFrame("front", 10.0, 10.0));
    assertTrue(tracker.isOnline("front"));

    // Out-of-order older packet (9.8 < 10.0) rejected and does not rewind latest timestamp.
    assertFalse(tracker.recordFrame("front", 9.8, 10.2));
    assertEquals(10.0, tracker.getLastFrameTimestampSeconds("front"), 1e-9);

    // Far-future timestamp (> now + 0.05s) rejected.
    assertFalse(tracker.recordFrame("front", 12.0, 10.5));
    assertEquals(10.0, tracker.getLastFrameTimestampSeconds("front"), 1e-9);

    // Non-finite frame timestamp rejected; if timeout has elapsed at now = 11.6s, transitions
    // OFFLINE cleanly.
    assertFalse(tracker.recordFrame("front", Double.NaN, 11.6));
    assertTrue(tracker.isOffline("front"));
    assertEquals(1L, tracker.getDisconnectCount("front"));

    // While OFFLINE, receiving an already-stale frame (timestamp 10.5 at now = 12.5, age 2.0 > 1.5)
    // must NOT falsely reconnect the camera!
    assertFalse(tracker.recordFrame("front", 10.5, 12.5));
    assertTrue(tracker.isOffline("front"));
    assertEquals(0L, tracker.getReconnectCount("front"));
    assertEquals(2, transitions.size()); // ONLINE -> OFFLINE only

    // Fresh frame within timeout reconnects cleanly.
    assertTrue(tracker.recordFrame("front", 12.98, 13.0));
    assertTrue(tracker.isOnline("front"));
    assertEquals(1L, tracker.getReconnectCount("front"));
    assertEquals(3, transitions.size());
  }

  @Test
  void acceptEstimateAndConsumerFusionGateNonFiniteAndUnregisteredCamerasCleanly() {
    MultiCamFailoverTracker tracker = new MultiCamFailoverTracker("front", "rear");

    VisionPoseEstimate goodFront = weightedEstimate("front", 2.0, 1.0, 0.0, 5.0);
    VisionPoseEstimate unknownCam = weightedEstimate("turret", 2.0, 1.0, 0.0, 5.0);
    VisionPoseEstimate nanFront =
        weightedEstimate("front", Double.NaN, 1.0, 0.0, 5.02);

    assertTrue(tracker.acceptEstimate(goodFront, 5.01));
    assertFalse(tracker.acceptEstimate(unknownCam, 5.01));
    assertFalse(tracker.acceptEstimate(nanFront, 5.03));

    assertEquals(1L, tracker.getAcceptedEstimateCount("front"));
    assertEquals(1L, tracker.getDroppedEstimateCount("front"));

    AtomicInteger consumerCount = new AtomicInteger();
    int fused =
        tracker.fuseSurviving(
            List.of(
                unknownCam,
                nanFront,
                weightedEstimate("rear", 2.1, 1.1, 0.0, 5.04)),
            5.05,
            est -> {
              assertEquals("rear", est.cameraName());
              consumerCount.incrementAndGet();
            });
    assertEquals(1, fused);
    assertEquals(1, consumerCount.get());
    assertTrue(tracker.isOnline("rear"));
  }

  @Test
  void resetClearsStatesAndCountersWhilePreservingTimeoutAndListener() {
    List<StateTransition> transitions = new ArrayList<>();
    MultiCamFailoverTracker tracker =
        new MultiCamFailoverTracker(Seconds.of(2.0), "front", "rear")
            .onStateTransition(transitions::add);

    tracker.recordFrame("front", 1.0, 1.0);
    tracker.evaluate(3.5);
    assertTrue(tracker.isOffline("front"));
    assertTrue(tracker.isOffline("rear"));
    assertTrue(tracker.getTotalTransitionCount() >= 2);

    tracker.reset();
    transitions.clear();

    assertEquals(2.0, tracker.getDisconnectTimeoutSeconds(), 1e-9);
    assertEquals(0L, tracker.getTotalTransitionCount());
    assertEquals(0L, tracker.getDisconnectCount("front"));
    assertEquals(CameraState.AWAITING_FIRST_FRAME, tracker.getState("front"));
    assertTrue(Double.isNaN(tracker.getLastFrameTimestampSeconds("front")));

    assertTrue(tracker.recordFrame("front", 10.0, 10.0));
    assertEquals(1, transitions.size());
    assertEquals(CameraState.ONLINE, tracker.getState("front"));
  }

  @Test
  void propertyRandomizedMultiCameraDropoutAndReconnectMaintainsStateMachineInvariants() {
    SplittableRandom rng = new SplittableRandom(20270101L);
    int numCameras = 5;
    String[] names = new String[numCameras];
    for (int i = 0; i < numCameras; i++) {
      names[i] = "cam" + i;
    }

    double timeout = 1.2;
    List<StateTransition> observed = new ArrayList<>();
    MultiCamFailoverTracker tracker =
        new MultiCamFailoverTracker(Seconds.of(timeout), names).onStateTransition(observed::add);

    CameraState[] lastEmittedState = new CameraState[numCameras];
    for (int i = 0; i < numCameras; i++) {
      lastEmittedState[i] = CameraState.AWAITING_FIRST_FRAME;
    }

    boolean[] simulatedLinkUp = new boolean[numCameras];
    for (int i = 0; i < numCameras; i++) {
      simulatedLinkUp[i] = true;
    }

    double now = 0.0;
    for (int step = 0; step < 2500; step++) {
      now += DT_50HZ;
      int beforeSize = observed.size();

      for (int c = 0; c < numCameras; c++) {
        // Randomly toggle simulated physical link with 1.5% probability per tick.
        if (rng.nextDouble() < 0.015) {
          simulatedLinkUp[c] = !simulatedLinkUp[c];
        }
        if (simulatedLinkUp[c]) {
          double latency = rng.nextDouble(0.005, 0.045);
          tracker.recordFrame(c, now - latency, now);
        }
      }
      tracker.evaluate(now);

      // Verify every emitted transition is strictly edge-triggered (never previous == new, and
      // previous matches the camera's prior state).
      for (int k = beforeSize; k < observed.size(); k++) {
        StateTransition tr = observed.get(k);
        int idx = tr.cameraIndex();
        assertEquals(lastEmittedState[idx], tr.previousState());
        assertTrue(tr.previousState() != tr.newState(), "Duplicate self-transition emitted");
        lastEmittedState[idx] = tr.newState();
      }

      // Verify state matches exact reference oracle from lastFrameTimestamp vs timeout.
      int onlineOracle = 0;
      int offlineOracle = 0;
      for (int c = 0; c < numCameras; c++) {
        assertEquals(lastEmittedState[c], tracker.getState(c));
        double lastTs = tracker.getLastFrameTimestampSeconds(c);
        double ref = Double.isNaN(lastTs) ? DT_50HZ : lastTs;
        if (now - ref > timeout + 1e-12) {
          assertEquals(CameraState.OFFLINE, tracker.getState(c));
          offlineOracle++;
        } else if (!Double.isNaN(lastTs)) {
          assertEquals(CameraState.ONLINE, tracker.getState(c));
          onlineOracle++;
        }
      }
      assertEquals(onlineOracle, tracker.getOnlineCameraCount());
      assertEquals(offlineOracle, tracker.getOfflineCameraCount());
    }

    assertEquals(observed.size(), tracker.getTotalTransitionCount());
    assertTrue(observed.size() > 20, "Random fuzz should exercise multiple failover cycles");
  }
}
