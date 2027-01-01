// Copyright (c) 2026 Yet Another Software Suite (YASS)
// SPDX-License-Identifier: LGPL-3.0-or-later

package yall.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import yall.sim.HailoRawDetectionSim.RawDetection;

class HailoRawDetectionSimTest {

  @Test
  void cornersFollowThePinholeModel() {
    // 82 by 56.2 degrees is a Limelight 4. The piece is 20 degrees to the right and level.
    double forward = 2.0;
    double left = -forward * Math.tan(Math.toRadians(20.0));
    RawDetection d =
        HailoRawDetectionSim.projectCameraFrameTarget(3, forward, left, 0.0, 0.2, 82.0, 56.2, 6.0)
            .orElseThrow();
    assertEquals(20.0, d.txncDeg(), 1e-9);
    assertEquals(0.0, d.tyncDeg(), 1e-9);

    double tanHalfH = Math.tan(Math.toRadians(41.0));
    double tanHalfV = Math.tan(Math.toRadians(28.1));
    double centerX = 0.5 * (d.corner0X() + d.corner1X());
    double centerY = 0.5 * (d.corner0Y() + d.corner3Y());
    // The center of the box is where a pinhole camera images that direction.
    assertEquals(Math.tan(Math.toRadians(20.0)) / tanHalfH, centerX, 1e-12);
    assertEquals(0.0, centerY, 1e-12);
    // The box is as wide and as high as a 0.2 m disc 2 m away.
    assertEquals(0.2 / forward / tanHalfH, d.corner1X() - d.corner0X(), 1e-12);
    assertEquals(0.2 / forward / tanHalfV, d.corner0Y() - d.corner3Y(), 1e-12);
    // The area is the box's share of the image.
    double share =
        (d.corner1X() - d.corner0X()) * (d.corner0Y() - d.corner3Y()) / 4.0;
    assertEquals(100.0 * share, d.taPercent(), 1e-9);
  }

  @Test
  void badArgumentsGiveNoDetection() {
    double nan = Double.NaN;
    assertTrue(
        HailoRawDetectionSim.projectCameraFrameTarget(0, 2, 0, 0, nan, 82, 56.2, 6).isEmpty());
    assertTrue(
        HailoRawDetectionSim.projectCameraFrameTarget(0, 2, 0, 0, 0.2, nan, 56.2, 6).isEmpty());
    assertTrue(
        HailoRawDetectionSim.projectCameraFrameTarget(0, 2, 0, 0, 0.2, 82, nan, 6).isEmpty());
    assertTrue(
        HailoRawDetectionSim.projectCameraFrameTarget(0, 2, 0, 0, 0.2, 82, 56.2, nan).isEmpty());
    assertTrue(
        HailoRawDetectionSim.projectCameraFrameTarget(0, 2, 0, 0, 0.2, 180, 56.2, 6).isEmpty());
    assertTrue(
        HailoRawDetectionSim.projectCameraFrameTarget(0, 2, 0, 0, 0.2, 82, 180, 6).isEmpty());
    // No range limit is fine.
    assertTrue(
        HailoRawDetectionSim.projectCameraFrameTarget(
                0, 2, 0, 0, 0.2, 82, 56.2, Double.POSITIVE_INFINITY)
            .isPresent());
  }

  @Test
  void aRaggedArrayGivesNoDetections() {
    assertTrue(HailoRawDetectionSim.fromRawDetectionsArray(new double[11]).isEmpty());
    assertTrue(HailoRawDetectionSim.fromRawDetectionsArray(new double[13]).isEmpty());
    assertEquals(2, HailoRawDetectionSim.fromRawDetectionsArray(new double[24]).size());
  }

  @Test
  void aClassIdOutOfRangeIsClamped() {
    double[] raw = new double[HailoRawDetectionSim.FIELDS_PER_DETECTION];
    raw[0] = 4294967297.0; // 2^32 + 1 wrapped around to 1 before.
    List<RawDetection> parsed = HailoRawDetectionSim.fromRawDetectionsArray(raw);
    assertEquals(Integer.MAX_VALUE, parsed.get(0).classId());
    raw[0] = -1e19;
    assertEquals(
        Integer.MIN_VALUE, HailoRawDetectionSim.fromRawDetectionsArray(raw).get(0).classId());
    raw[0] = 7.0;
    assertEquals(7, HailoRawDetectionSim.fromRawDetectionsArray(raw).get(0).classId());
  }
}
