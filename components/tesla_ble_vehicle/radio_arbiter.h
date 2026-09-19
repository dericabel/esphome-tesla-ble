#pragma once

#include <cstdint>

namespace esphome {
namespace tesla_ble_vehicle {

// Serialises request/response exchanges across vehicles that share one ESP32.
//
// Each vehicle alone polls cleanly, but when two cars' exchanges overlap on the
// single 2.4 GHz radio (also shared with Wi-Fi) responses get lost: polls time
// out with "Max retries exceeded" and "Command step timeout". So only one
// vehicle may have an exchange in flight at a time.
//
// A participant holds the radio from its first TX chunk until a complete
// response frame has arrived (the adapter parses the 2-byte length prefix), or,
// as a fallback, until notifications go quiet for RX_QUIET_MS, or until
// NO_RESPONSE_MS pass without any response. If another participant is waiting,
// the holder yields at the next exchange boundary instead of chaining its next
// command, so a multi-command poll can't starve the other car.
//
// Participants are opaque pointers (the per-vehicle BLE adapter). Pure logic
// with no ESPHome or tesla-ble dependency so it can be unit-tested in isolation
// (see tests/test_radio_arbiter.cpp). Unsigned millisecond arithmetic stays
// correct across the ~49 day millis() wraparound.
class RadioArbiter {
 public:
  // Fallback when no complete frame was seen: response considered over after
  // this long without another notification. Notifications arrive about one per
  // connection event and the car can skip events, so keep this well above that.
  static constexpr uint32_t RX_QUIET_MS = 400;
  // Give up waiting for a response (the vehicle library retries on its own)
  static constexpr uint32_t NO_RESPONSE_MS = 1000;
  // Holder still transmitting but making no progress (e.g. link congested)
  static constexpr uint32_t STALLED_TX_MS = 3000;
  // A waiter that stopped asking no longer blocks the holder from chaining
  static constexpr uint32_t WAITER_STALE_MS = 3000;

  // May `who` send its next TX chunk now? Acquires the radio if it is free.
  // Call before every chunk; a false return means "keep it queued, ask again".
  bool try_acquire(const void *who, uint32_t now_ms) {
    expire_(now_ms);

    if (owner_ == who) {
      // Starting the next exchange after our response finished: yield if
      // someone else has been waiting.
      if (!tx_pending_ && got_rx_ && other_waiting_(who, now_ms)) {
        owner_ = nullptr;
        note_waiter_(who, now_ms);
        return false;
      }
      begin_exchange_(now_ms);
      return true;
    }

    if (owner_ != nullptr) {
      note_waiter_(who, now_ms);
      return false;
    }

    // Free. If we held it last and someone else is waiting, let them go first.
    if (last_owner_ == who && other_waiting_(who, now_ms)) {
      return false;
    }

    owner_ = who;
    last_owner_ = who;
    if (waiter_ == who) waiter_ = nullptr;
    begin_exchange_(now_ms);
    return true;
  }

  // A TX chunk from `who` went out.
  void on_tx(const void *who, uint32_t now_ms) {
    if (owner_ == who) last_activity_ms_ = now_ms;
  }

  // `who` has nothing left to send; now waiting for the response.
  void on_tx_done(const void *who, uint32_t now_ms) {
    if (owner_ == who && tx_pending_) {
      tx_pending_ = false;
      last_activity_ms_ = now_ms;
    }
  }

  // A notification (response chunk) arrived for `who`.
  void on_rx(const void *who, uint32_t now_ms) {
    if (owner_ == who) {
      got_rx_ = true;
      last_activity_ms_ = now_ms;
    }
  }

  // A complete response frame arrived for `who`: its exchange is over.
  void on_rx_complete(const void *who, uint32_t now_ms) {
    if (owner_ == who) {
      got_rx_ = true;
      rx_complete_ = true;
      last_activity_ms_ = now_ms;
    }
  }

  // `who` went away (disconnect / queue teardown): free the radio.
  void release(const void *who) {
    if (owner_ == who) owner_ = nullptr;
    if (waiter_ == who) waiter_ = nullptr;
  }

  const void *owner() const { return owner_; }

 private:
  void begin_exchange_(uint32_t now_ms) {
    tx_pending_ = true;
    got_rx_ = false;
    rx_complete_ = false;
    last_activity_ms_ = now_ms;
  }

  void expire_(uint32_t now_ms) {
    if (owner_ == nullptr) return;
    const uint32_t idle = now_ms - last_activity_ms_;
    const bool done = !tx_pending_ && (rx_complete_ || (got_rx_ && idle >= RX_QUIET_MS) ||
                                       (!got_rx_ && idle >= NO_RESPONSE_MS));
    const bool stalled = tx_pending_ && idle >= STALLED_TX_MS;
    if (done || stalled) owner_ = nullptr;
  }

  void note_waiter_(const void *who, uint32_t now_ms) {
    if (waiter_ == who) {
      waiter_seen_ms_ = now_ms;
      return;
    }
    if (waiter_ == nullptr || now_ms - waiter_seen_ms_ >= WAITER_STALE_MS) {
      waiter_ = who;
      waiter_seen_ms_ = now_ms;
    }
  }

  bool other_waiting_(const void *who, uint32_t now_ms) const {
    return waiter_ != nullptr && waiter_ != who && now_ms - waiter_seen_ms_ < WAITER_STALE_MS;
  }

  const void *owner_{nullptr};
  const void *last_owner_{nullptr};
  const void *waiter_{nullptr};
  uint32_t waiter_seen_ms_{0};
  uint32_t last_activity_ms_{0};
  bool tx_pending_{false};
  bool got_rx_{false};
  bool rx_complete_{false};
};

}  // namespace tesla_ble_vehicle
}  // namespace esphome
