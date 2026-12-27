// Copyright (c) 2026 Yet Another Software Suite (YASS)
// SPDX-License-Identifier: LGPL-3.0-or-later

package yall.cameras;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.OptionalInt;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

class QuestNavAlertHooksTest {

  @Test
  void anUnknownBatteryLevelNeitherRaisesNorClearsTheAlert() {
    AtomicInteger lowBatteries = new AtomicInteger();
    QuestNavAlertHooks hooks =
        new QuestNavAlertHooks(20.0, () -> {}, () -> {}, lowBatteries::incrementAndGet);

    // Unknown from the start: no alert, whatever stands in for "no reading".
    hooks.update(true, true, Double.NaN);
    hooks.update(true, true, -1.0);
    hooks.update(true, true, 101.0);
    hooks.update(true, true, OptionalInt.empty());
    assertEquals(0, lowBatteries.get());
    assertFalse(hooks.isLowBattery());

    hooks.update(true, true, OptionalInt.of(18));
    assertEquals(1, lowBatteries.get());

    // The reading drops out during a short disconnect and comes back: still one alert.
    hooks.update(false, true, OptionalInt.empty());
    assertTrue(hooks.isLowBattery());
    hooks.update(true, true, OptionalInt.of(18));
    assertEquals(1, lowBatteries.get());

    // Charged above the threshold, then low again: a new alert.
    hooks.update(true, true, OptionalInt.of(21));
    assertFalse(hooks.isLowBattery());
    hooks.update(true, true, OptionalInt.of(20));
    assertEquals(2, lowBatteries.get());
  }

  @Test
  void aCallbackThatThrowsStillFiresOnceAndLetsTheOthersRun() {
    AtomicInteger disconnects = new AtomicInteger();
    AtomicInteger trackingLosses = new AtomicInteger();
    AtomicInteger lowBatteries = new AtomicInteger();
    QuestNavAlertHooks hooks =
        new QuestNavAlertHooks(
            20.0,
            () -> {
              disconnects.incrementAndGet();
              throw new IllegalStateException("disconnected callback");
            },
            () -> {
              trackingLosses.incrementAndGet();
              throw new IllegalStateException("tracking callback");
            },
            lowBatteries::incrementAndGet);

    // Tracking is lost and the battery is low on the same call.
    assertThrows(IllegalStateException.class, () -> hooks.update(true, false, 10.0));
    assertEquals(1, trackingLosses.get());
    assertEquals(1, lowBatteries.get());
    assertTrue(hooks.isTrackingLost());
    assertTrue(hooks.isLowBattery());

    // The same faults on the next loop are not new.
    hooks.update(true, false, 10.0);
    assertEquals(1, trackingLosses.get());
    assertEquals(1, lowBatteries.get());

    assertThrows(IllegalStateException.class, () -> hooks.update(false, false, 10.0));
    hooks.update(false, false, 10.0);
    assertEquals(1, disconnects.get());
    assertTrue(hooks.isDisconnected());
  }

  @Test
  void trackingLossIsReportedAgainAfterAReconnect() {
    AtomicInteger trackingLosses = new AtomicInteger();
    QuestNavAlertHooks hooks =
        new QuestNavAlertHooks(20.0, () -> {}, trackingLosses::incrementAndGet, () -> {});

    hooks.update(true, false, 90.0);
    hooks.update(false, false, 90.0);
    assertFalse(hooks.isTrackingLost());
    hooks.update(true, false, 90.0);
    assertEquals(2, trackingLosses.get());
  }
}
