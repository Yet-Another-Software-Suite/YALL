// Copyright (c) 2026 Yet Another Software Suite (YASS)
// SPDX-License-Identifier: LGPL-3.0-or-later

package yall.cameras;

import java.util.Objects;
import java.util.OptionalDouble;

/**
 * FRC 2910 {@code scaledTx} calibration: corrects the scale of a Limelight's {@code tx} against the
 * robot's gyro.
 *
 * <p>The correction is linear in the angle: {@code (tx - offset) * ratio}. A lens whose focal
 * length is off scales the tangent of the angle instead, so the exact correction is {@code atan(k *
 * tan(tx))}. The linear one matches it at the center of the image and drifts toward the edges. For
 * a ratio within 2 % of 1 the two differ by up to 0.11 degree at 30 degrees and 0.26 degree at 41
 * degrees, the edge of a Limelight 4's view.
 *
 * <p>FRC 2910's public robot code divides {@code tx} by its constant, the change in {@code tx} over
 * the change in gyro heading. This class multiplies, so {@code gyroToTxScaleRatio} is the
 * reciprocal of such a constant.
 */
public final class LimelightScaledTx {

  /**
   * Calibrated linear {@code scaledTx} parameters (FRC 2910 pattern) correcting Limelight {@code
   * tx} scaling against a Pigeon 2 / robot gyro reference.
   *
   * @param gyroToTxScaleRatio Positive multiplicative ratio {@code dGyro / dTx} (1.0 = unscaled).
   * @param txOffsetDeg Constant camera mounting yaw offset in degrees subtracted before scaling.
   */
  public record ScaledTxCalibration(double gyroToTxScaleRatio, double txOffsetDeg) {
    /** Identity calibration (scale = 1.0, offset = 0.0 deg). */
    public static final ScaledTxCalibration IDENTITY = new ScaledTxCalibration(1.0, 0.0);

    /** Compact constructor validating finite positive scale ratio. */
    public ScaledTxCalibration {
      if (!Double.isFinite(gyroToTxScaleRatio) || gyroToTxScaleRatio <= 0.0) {
        throw new IllegalArgumentException("gyroToTxScaleRatio must be finite and > 0");
      }
      if (!Double.isFinite(txOffsetDeg)) {
        throw new IllegalArgumentException("txOffsetDeg must be finite");
      }
    }
  }

  private static final double MIN_CALIBRATION_DELTA_DEG = 1e-3;

  private LimelightScaledTx() {}

  /**
   * Applies FRC 2910 linear {@code scaledTx} calibration to a raw Limelight {@code tx} angle in
   * degrees.
   *
   * @param rawTxDeg Raw Limelight horizontal target offset in degrees.
   * @param calibration Linear calibration parameters.
   * @return Calibrated horizontal offset in degrees, or NaN if {@code rawTxDeg} is non-finite, so
   *     that a missing reading can't pass for a centered target.
   */
  public static double applyScaledTxDeg(double rawTxDeg, ScaledTxCalibration calibration) {
    Objects.requireNonNull(calibration, "calibration");
    if (!Double.isFinite(rawTxDeg)) {
      return Double.NaN;
    }
    return (rawTxDeg - calibration.txOffsetDeg()) * calibration.gyroToTxScaleRatio();
  }

  /**
   * Fits a positive linear {@code gyroToTxScaleRatio} from a stationary rotation sweep comparing
   * gyro delta against Limelight {@code tx} delta.
   *
   * <p>Use a target that is far away compared with the camera's distance from the robot's center of
   * rotation. With the camera {@code r} in front of that center and the target {@code d} from it,
   * turning in place moves {@code tx} by {@code d / (d - r)} times the gyro's change, so the ratio
   * comes out near {@code 1 - r / d} even with a perfect lens: 0.9 for a camera 0.3 m out and a
   * target 3 m away. Deltas under 0.001 degree of {@code tx} are refused.
   *
   * @param measuredGyroDeltaDeg Reference gyro heading change in degrees.
   * @param measuredTxDeltaDeg Observed Limelight {@code tx} change in degrees.
   * @return Positive scale ratio, or {@link OptionalDouble#empty()} if inputs are degenerate.
   */
  public static OptionalDouble fitGyroToTxRatio(
      double measuredGyroDeltaDeg, double measuredTxDeltaDeg) {
    if (!Double.isFinite(measuredGyroDeltaDeg)
        || !Double.isFinite(measuredTxDeltaDeg)
        || Math.abs(measuredTxDeltaDeg) < MIN_CALIBRATION_DELTA_DEG) {
      return OptionalDouble.empty();
    }
    double ratio = measuredGyroDeltaDeg / measuredTxDeltaDeg;
    if (!Double.isFinite(ratio) || ratio <= 0.0) {
      return OptionalDouble.empty();
    }
    return OptionalDouble.of(ratio);
  }
}
