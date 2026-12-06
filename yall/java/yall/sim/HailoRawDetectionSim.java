// Copyright (c) 2026 Yet Another Software Suite (YASS)
// SPDX-License-Identifier: LGPL-3.0-or-later

package yall.sim;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;

/**
 * Simulated Hailo-8 neural detector {@code rawdetections} packer, parser, and pinhole projector
 * matching Limelight OS's 12-double-per-detection NetworkTables layout.
 */
public final class HailoRawDetectionSim {

  /** Number of doubles per detection in Limelight OS {@code rawdetections}. */
  public static final int FIELDS_PER_DETECTION = 12;

  private HailoRawDetectionSim() {}

  /**
   * Single Limelight / Hailo-8 neural detection entry.
   *
   * @param classId Neural class ID.
   * @param txncDeg Horizontal offset from principal pixel in degrees.
   * @param tyncDeg Vertical offset from principal pixel in degrees.
   * @param taPercent Target bounding box area percentage in {@code [0, 100]}.
   * @param corner0X Top-left normalized X corner.
   * @param corner0Y Top-left normalized Y corner.
   * @param corner1X Top-right normalized X corner.
   * @param corner1Y Top-right normalized Y corner.
   * @param corner2X Bottom-right normalized X corner.
   * @param corner2Y Bottom-right normalized Y corner.
   * @param corner3X Bottom-left normalized X corner.
   * @param corner3Y Bottom-left normalized Y corner.
   */
  public record RawDetection(
      int classId,
      double txncDeg,
      double tyncDeg,
      double taPercent,
      double corner0X,
      double corner0Y,
      double corner1X,
      double corner1Y,
      double corner2X,
      double corner2Y,
      double corner3X,
      double corner3Y) {}

  /** Packs detections into the flat Limelight OS {@code rawdetections} double array. */
  public static double[] toRawDetectionsArray(List<RawDetection> detections) {
    Objects.requireNonNull(detections, "detections");
    double[] out = new double[detections.size() * FIELDS_PER_DETECTION];
    for (int i = 0; i < detections.size(); i++) {
      RawDetection d = Objects.requireNonNull(detections.get(i), "detection");
      int base = i * FIELDS_PER_DETECTION;
      out[base] = d.classId();
      out[base + 1] = d.txncDeg();
      out[base + 2] = d.tyncDeg();
      out[base + 3] = d.taPercent();
      out[base + 4] = d.corner0X();
      out[base + 5] = d.corner0Y();
      out[base + 6] = d.corner1X();
      out[base + 7] = d.corner1Y();
      out[base + 8] = d.corner2X();
      out[base + 9] = d.corner2Y();
      out[base + 10] = d.corner3X();
      out[base + 11] = d.corner3Y();
    }
    return out;
  }

  /** Parses a flat Limelight OS {@code rawdetections} double array into typed detections. */
  public static List<RawDetection> fromRawDetectionsArray(double[] raw) {
    Objects.requireNonNull(raw, "raw");
    int count = raw.length / FIELDS_PER_DETECTION;
    List<RawDetection> list = new ArrayList<>(count);
    for (int i = 0; i < count; i++) {
      int base = i * FIELDS_PER_DETECTION;
      list.add(
          new RawDetection(
              (int) Math.round(raw[base]),
              raw[base + 1],
              raw[base + 2],
              raw[base + 3],
              raw[base + 4],
              raw[base + 5],
              raw[base + 6],
              raw[base + 7],
              raw[base + 8],
              raw[base + 9],
              raw[base + 10],
              raw[base + 11]));
    }
    return List.copyOf(list);
  }

  /**
   * Projects a camera-frame 3D game piece into a simulated Hailo-8 {@link RawDetection} if inside
   * the camera frustum and range.
   *
   * @param classId Neural class ID for the game piece.
   * @param forwardMeters Camera-frame +X forward distance in meters.
   * @param leftMeters Camera-frame +Y left offset in meters.
   * @param upMeters Camera-frame +Z up offset in meters.
   * @param objectDiameterMeters Physical diameter of the game piece in meters.
   * @param horizontalFovDeg Camera horizontal field of view in degrees.
   * @param verticalFovDeg Camera vertical field of view in degrees.
   * @param maxRangeMeters Maximum detection range in meters.
   * @return Simulated {@link RawDetection}, or {@link Optional#empty()} if out of frustum/range.
   */
  public static Optional<RawDetection> projectCameraFrameTarget(
      int classId,
      double forwardMeters,
      double leftMeters,
      double upMeters,
      double objectDiameterMeters,
      double horizontalFovDeg,
      double verticalFovDeg,
      double maxRangeMeters) {
    if (!Double.isFinite(forwardMeters)
        || !Double.isFinite(leftMeters)
        || !Double.isFinite(upMeters)
        || forwardMeters <= 0.05
        || forwardMeters > maxRangeMeters
        || objectDiameterMeters <= 0.0
        || horizontalFovDeg <= 0.0
        || verticalFovDeg <= 0.0) {
      return Optional.empty();
    }
    // Limelight tx convention: +tx is target to the RIGHT of crosshair (-leftMeters)
    double txDeg = Math.toDegrees(Math.atan2(-leftMeters, forwardMeters));
    double tyDeg = Math.toDegrees(Math.atan2(upMeters, forwardMeters));
    double halfHfov = 0.5 * horizontalFovDeg;
    double halfVfov = 0.5 * verticalFovDeg;
    if (Math.abs(txDeg) > halfHfov || Math.abs(tyDeg) > halfVfov) {
      return Optional.empty();
    }

    double angularSpanDeg = Math.toDegrees(2.0 * Math.atan2(0.5 * objectDiameterMeters, forwardMeters));
    double normHalfW = Math.min(1.0, angularSpanDeg / horizontalFovDeg);
    double normHalfH = Math.min(1.0, angularSpanDeg / verticalFovDeg);
    double cx = txDeg / halfHfov;
    double cy = tyDeg / halfVfov;
    double taPercent = Math.min(100.0, 100.0 * normHalfW * normHalfH);

    return Optional.of(
        new RawDetection(
            classId,
            txDeg,
            tyDeg,
            taPercent,
            cx - normHalfW,
            cy + normHalfH,
            cx + normHalfW,
            cy + normHalfH,
            cx + normHalfW,
            cy - normHalfH,
            cx - normHalfW,
            cy - normHalfH));
  }
}
