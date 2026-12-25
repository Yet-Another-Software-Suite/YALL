// Copyright (c) 2026 Yet Another Software Suite (YASS)
// SPDX-License-Identifier: LGPL-3.0-or-later

package yall.cameras;

import java.util.Objects;

/**
 * Rising-edge lifecycle alert hooks for QuestNav ({@code onDisconnected}, {@code onTrackingLost},
 * and {@code onLowBattery}).
 */
public final class QuestNavAlertHooks {

  /** Default Quest headset low-battery warning threshold in percent. */
  public static final double DEFAULT_LOW_BATTERY_PCT = 20.0;

  private final double lowBatteryThresholdPct;
  private final Runnable onDisconnected;
  private final Runnable onTrackingLost;
  private final Runnable onLowBattery;

  private boolean disconnectedActive = false;
  private boolean trackingLostActive = false;
  private boolean lowBatteryActive = false;

  /**
   * Creates QuestNav lifecycle alert hooks.
   *
   * @param lowBatteryThresholdPct Battery percentage at or below which low-battery alert triggers.
   * @param onDisconnected Callback fired on rising edge of Quest disconnect.
   * @param onTrackingLost Callback fired on rising edge of SLAM tracking loss (while connected).
   * @param onLowBattery Callback fired on rising edge of low battery.
   */
  public QuestNavAlertHooks(
      double lowBatteryThresholdPct,
      Runnable onDisconnected,
      Runnable onTrackingLost,
      Runnable onLowBattery) {
    if (!Double.isFinite(lowBatteryThresholdPct)
        || lowBatteryThresholdPct < 0.0
        || lowBatteryThresholdPct > 100.0) {
      throw new IllegalArgumentException("lowBatteryThresholdPct must be in [0, 100]");
    }
    this.lowBatteryThresholdPct = lowBatteryThresholdPct;
    this.onDisconnected = Objects.requireNonNull(onDisconnected, "onDisconnected");
    this.onTrackingLost = Objects.requireNonNull(onTrackingLost, "onTrackingLost");
    this.onLowBattery = Objects.requireNonNull(onLowBattery, "onLowBattery");
  }

  /**
   * Evaluates current QuestNav telemetry and invokes callbacks on rising-edge fault transitions.
   *
   * @param connected Whether the QuestNav bridge is connected.
   * @param tracking Whether 6-DoF SLAM tracking is currently valid.
   * @param batteryPercent Current Quest headset battery percentage in {@code [0, 100]}.
   */
  public void update(boolean connected, boolean tracking, double batteryPercent) {
    boolean nextDisconnected = !connected;
    if (nextDisconnected && !disconnectedActive) {
      onDisconnected.run();
    }
    disconnectedActive = nextDisconnected;

    boolean nextTrackingLost = connected && !tracking;
    if (nextTrackingLost && !trackingLostActive) {
      onTrackingLost.run();
    }
    trackingLostActive = nextTrackingLost;

    boolean nextLowBattery =
        Double.isFinite(batteryPercent) && batteryPercent <= lowBatteryThresholdPct;
    if (nextLowBattery && !lowBatteryActive) {
      onLowBattery.run();
    }
    lowBatteryActive = nextLowBattery;
  }

  /** Returns {@code true} if QuestNav is currently disconnected. */
  public boolean isDisconnected() {
    return disconnectedActive;
  }

  /** Returns {@code true} if QuestNav is connected but has lost SLAM tracking. */
  public boolean isTrackingLost() {
    return trackingLostActive;
  }

  /** Returns {@code true} if QuestNav battery is at or below the configured threshold. */
  public boolean isLowBattery() {
    return lowBatteryActive;
  }

  /** Clears all latched fault states. */
  public void reset() {
    disconnectedActive = false;
    trackingLostActive = false;
    lowBatteryActive = false;
  }
}
