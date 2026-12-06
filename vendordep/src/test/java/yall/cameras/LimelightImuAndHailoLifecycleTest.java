// Copyright (c) 2026 Yet Another Software Suite (YASS)
// SPDX-License-Identifier: LGPL-3.0-or-later

package yall.cameras;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.SplittableRandom;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;
import yall.cameras.LimelightImuLifecycle.ImuMode;
import yall.cameras.LimelightImuLifecycle.ScaledTxCalibration;
import yall.sim.HailoRawDetectionSim;
import yall.sim.HailoRawDetectionSim.RawDetection;

class LimelightImuAndHailoLifecycleTest {

  @Test
  void limelightImuLifecycleTransitionsMode1DisabledToMode4EnabledWithoutRedundantWrites() {
    LimelightImuLifecycle lifecycle = new LimelightImuLifecycle();
    assertEquals(ImuMode.EXTERNAL_SEED, lifecycle.getCurrentMode());
    assertTrue(lifecycle.update(false).isEmpty());

    Optional<ImuMode> onEnable = lifecycle.update(true);
    assertTrue(onEnable.isPresent());
    assertEquals(ImuMode.INTERNAL_EXTERNAL_ASSIST, onEnable.orElseThrow());
    assertEquals(4, onEnable.orElseThrow().getModeId());
    assertTrue(lifecycle.update(true).isEmpty());

    Optional<ImuMode> onDisable = lifecycle.update(false);
    assertTrue(onDisable.isPresent());
    assertEquals(ImuMode.EXTERNAL_SEED, onDisable.orElseThrow());
    assertEquals(1, onDisable.orElseThrow().getModeId());
  }

  @Test
  void scaledTxCalibrationAppliesLinearRatioAndFitsGyroDelta() {
    double ratio = LimelightImuLifecycle.fitGyroToTxRatio(30.6, 30.0).orElseThrow();
    assertEquals(1.02, ratio, 1e-6);
    ScaledTxCalibration cal = new ScaledTxCalibration(ratio, 0.5);
    assertEquals(10.2, LimelightImuLifecycle.applyScaledTxDeg(10.5, cal), 1e-6);
    assertEquals(0.0, LimelightImuLifecycle.applyScaledTxDeg(Double.NaN, cal), 1e-9);
    assertTrue(LimelightImuLifecycle.fitGyroToTxRatio(10.0, 0.0).isEmpty());
  }

  @Test
  void questNavAlertHooksFireOncePerFaultEdgeAndResetOnRecovery() {
    AtomicInteger disconnects = new AtomicInteger();
    AtomicInteger trackingLosses = new AtomicInteger();
    AtomicInteger lowBatteries = new AtomicInteger();
    QuestNavAlertHooks hooks =
        new QuestNavAlertHooks(
            20.0,
            disconnects::incrementAndGet,
            trackingLosses::incrementAndGet,
            lowBatteries::incrementAndGet);

    hooks.update(true, true, 85.0);
    assertFalse(hooks.isDisconnected());
    assertFalse(hooks.isTrackingLost());
    assertFalse(hooks.isLowBattery());

    hooks.update(true, false, 18.0);
    hooks.update(true, false, 17.0);
    assertEquals(0, disconnects.get());
    assertEquals(1, trackingLosses.get());
    assertEquals(1, lowBatteries.get());

    hooks.update(false, false, 17.0);
    hooks.update(false, false, 16.0);
    assertEquals(1, disconnects.get());
    assertTrue(hooks.isDisconnected());
  }

  @Test
  void hailoRawDetectionSimRoundTripsAndProjectsFrustumTargetsDeterministically() {
    SplittableRandom rng = new SplittableRandom(20262910L);
    for (int i = 0; i < 64; i++) {
      double fwd = 0.5 + rng.nextDouble() * 5.0;
      double left = (rng.nextDouble() - 0.5) * 2.0;
      double up = (rng.nextDouble() - 0.5) * 0.6;
      Optional<RawDetection> det =
          HailoRawDetectionSim.projectCameraFrameTarget(0, fwd, left, up, 0.15, 80.0, 56.0, 6.0);
      if (det.isPresent()) {
        double[] packed = HailoRawDetectionSim.toRawDetectionsArray(List.of(det.orElseThrow()));
        assertEquals(HailoRawDetectionSim.FIELDS_PER_DETECTION, packed.length);
        List<RawDetection> parsed = HailoRawDetectionSim.fromRawDetectionsArray(packed);
        assertEquals(1, parsed.size());
        assertEquals(det.orElseThrow().txncDeg(), parsed.get(0).txncDeg(), 1e-9);
        assertTrue(parsed.get(0).taPercent() > 0.0 && parsed.get(0).taPercent() <= 100.0);
      }
    }
    assertTrue(
        HailoRawDetectionSim.projectCameraFrameTarget(0, 8.5, 0.0, 0.0, 0.15, 80.0, 56.0, 6.0)
            .isEmpty());
  }
}
