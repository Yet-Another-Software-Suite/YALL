// Copyright (c) 2026 Yet Another Software Suite (YASS)
// SPDX-License-Identifier: LGPL-3.0-or-later

package yall.cameras;

import java.util.Objects;
import java.util.OptionalInt;

/**
 * Rising-edge lifecycle alert hooks for QuestNav ({@code onDisconnected}, {@code onTrackingLost},
 * and {@code onLowBattery}).
 *
 * <p>QuestNav has callbacks of the same names, which fire from {@code QuestNav.commandPeriodic()}.
 * These hooks take plain values instead, so they also work where that method never runs, such as
 * with a simulated headset. Call {@link #update(boolean, boolean, OptionalInt)} once per loop, for
 * example with {@code quest.isConnected()}, {@code quest.isTracking()} and {@code
 * quest.getBatteryPercent()}.
 *
 * <p>Each callback runs once when its fault starts. Tracking loss is only reported while connected,
 * because the tracking flag of a disconnected headset is the last one it sent. A headset that
 * reconnects and still isn't tracking reports the loss again.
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
   * @param batteryPercent Current Quest headset battery percentage in {@code [0, 100]}. Any other
   *     value, NaN included, means the level is unknown: the low-battery state stays as it was.
   */
  public void update(boolean connected, boolean tracking, double batteryPercent) {
    boolean nextDisconnected = !connected;
    boolean nextTrackingLost = connected && !tracking;
    // An unknown level neither raises the alert nor clears it. Clearing it would raise it a second
    // time when the reading comes back, for example after a short disconnect.
    boolean batteryKnown = batteryPercent >= 0.0 && batteryPercent <= 100.0;
    boolean nextLowBattery =
        batteryKnown ? batteryPercent <= lowBatteryThresholdPct : lowBatteryActive;

    boolean fireDisconnected = nextDisconnected && !disconnectedActive;
    boolean fireTrackingLost = nextTrackingLost && !trackingLostActive;
    boolean fireLowBattery = nextLowBattery && !lowBatteryActive;

    // Store the new state before any callback runs. A callback that throws then can't make its
    // alert fire again on the next call, or keep the other two from being checked.
    disconnectedActive = nextDisconnected;
    trackingLostActive = nextTrackingLost;
    lowBatteryActive = nextLowBattery;

    try {
      if (fireDisconnected) {
        onDisconnected.run();
      }
    } finally {
      try {
        if (fireTrackingLost) {
          onTrackingLost.run();
        }
      } finally {
        if (fireLowBattery) {
          onLowBattery.run();
        }
      }
    }
  }

  /**
   * Evaluates current QuestNav telemetry, taking the battery level as QuestNav's {@code
   * getBatteryPercent()} returns it.
   *
   * @param connected Whether the QuestNav bridge is connected.
   * @param tracking Whether 6-DoF SLAM tracking is currently valid.
   * @param batteryPercent Current Quest headset battery percentage, or empty while it is unknown.
   */
  public void update(boolean connected, boolean tracking, OptionalInt batteryPercent) {
    Objects.requireNonNull(batteryPercent, "batteryPercent");
    update(
        connected, tracking, batteryPercent.isPresent() ? batteryPercent.getAsInt() : Double.NaN);
  }

  /**
   * Whether QuestNav is currently disconnected.
   *
   * @return {@code true} if disconnected.
   */
  public boolean isDisconnected() {
    return disconnectedActive;
  }

  /**
   * Whether QuestNav is connected but has lost SLAM tracking.
   *
   * @return {@code true} if connected and not tracking.
   */
  public boolean isTrackingLost() {
    return trackingLostActive;
  }

  /**
   * Whether QuestNav battery is at or below the configured threshold, going by the last known
   * level.
   *
   * @return {@code true} if the battery is low.
   */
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
