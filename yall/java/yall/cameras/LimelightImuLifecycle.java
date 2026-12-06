// Copyright (c) 2026 Yet Another Software Suite (YASS)
// SPDX-License-Identifier: LGPL-3.0-or-later

package yall.cameras;

import java.util.Objects;
import java.util.Optional;
import java.util.OptionalDouble;

/**
 * Limelight 4 IMU mode lifecycle state machine and FRC 2910 {@code scaledTx} gyro-to-camera ratio
 * calibration helper.
 *
 * <p>Lifecycle behavior:
 *
 * <ul>
 *   <li><b>Disabled:</b> commands IMU Mode 1 ({@link ImuMode#EXTERNAL_SEED}) so the Limelight 4
 *       internal IMU stays seeded to the robot gyro.
 *   <li><b>Enabled:</b> transitions to IMU Mode 4 ({@link ImuMode#INTERNAL_EXTERNAL_ASSIST}) for
 *       high-rate internal IMU fusion assisted by the external robot gyro.
 * </ul>
 */
public final class LimelightImuLifecycle {

  /** Limelight 4 {@code imumode_set} operating modes. */
  public enum ImuMode {
    EXTERNAL_ONLY(0),
    EXTERNAL_SEED(1),
    INTERNAL_ONLY(2),
    INTERNAL_MT1_ASSIST(3),
    INTERNAL_EXTERNAL_ASSIST(4);

    private final int modeId;

    ImuMode(int modeId) {
      this.modeId = modeId;
    }

    /** Returns the NetworkTables {@code imumode_set} integer value. */
    public int getModeId() {
      return modeId;
    }
  }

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

  private ImuMode currentMode;

  /** Creates a lifecycle controller initialized in {@link ImuMode#EXTERNAL_SEED} (Mode 1). */
  public LimelightImuLifecycle() {
    this.currentMode = ImuMode.EXTERNAL_SEED;
  }

  /** Returns the desired Limelight 4 IMU mode for the given robot enabled state. */
  public static ImuMode desiredMode(boolean robotEnabled) {
    return robotEnabled ? ImuMode.INTERNAL_EXTERNAL_ASSIST : ImuMode.EXTERNAL_SEED;
  }

  /**
   * Updates the lifecycle state machine and returns the new {@link ImuMode} only when a transition
   * occurs so callers avoid redundant NetworkTables writes.
   *
   * @param robotEnabled {@code true} when the robot is enabled, {@code false} when disabled.
   * @return Newly commanded {@link ImuMode} on transition, or {@link Optional#empty()} if unchanged.
   */
  public Optional<ImuMode> update(boolean robotEnabled) {
    ImuMode next = desiredMode(robotEnabled);
    if (next != currentMode) {
      currentMode = next;
      return Optional.of(next);
    }
    return Optional.empty();
  }

  /** Returns the active {@link ImuMode}. */
  public ImuMode getCurrentMode() {
    return currentMode;
  }

  /** Resets back to {@link ImuMode#EXTERNAL_SEED} (Mode 1). */
  public void reset() {
    currentMode = ImuMode.EXTERNAL_SEED;
  }

  /**
   * Applies FRC 2910 linear {@code scaledTx} calibration to a raw Limelight {@code tx} angle in
   * degrees.
   *
   * @param rawTxDeg Raw Limelight horizontal target offset in degrees.
   * @param calibration Linear calibration parameters.
   * @return Calibrated horizontal offset in degrees, or {@code 0.0} if {@code rawTxDeg} is
   *     non-finite.
   */
  public static double applyScaledTxDeg(double rawTxDeg, ScaledTxCalibration calibration) {
    Objects.requireNonNull(calibration, "calibration");
    if (!Double.isFinite(rawTxDeg)) {
      return 0.0;
    }
    return (rawTxDeg - calibration.txOffsetDeg()) * calibration.gyroToTxScaleRatio();
  }

  /**
   * Fits a positive linear {@code gyroToTxScaleRatio} from a stationary rotation sweep comparing
   * gyro delta against Limelight {@code tx} delta.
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
