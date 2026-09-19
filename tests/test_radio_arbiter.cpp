// Behavioural tests for RadioArbiter (components/tesla_ble_vehicle/
// radio_arbiter.h). No ESPHome or tesla-ble dependency - builds with a plain
// C++ compiler:  make test-cpp  (or just  make test).
//
// Two vehicles on one ESP32 each polled cleanly alone, but overlapping
// exchanges lost responses on the shared radio. The arbiter lets only one
// vehicle have an exchange in flight at a time.
//
// Scenarios covered:
//  - a free radio is granted; a second participant waits while it is held
//  - the holder keeps the radio for its whole message and until its response
//    goes quiet; then the waiter gets it
//  - a complete response frame releases the radio without waiting
//  - no response at all releases the radio after NO_RESPONSE_MS
//  - with nobody waiting the holder may chain commands back to back
//  - with someone waiting the holder yields at the next exchange boundary
//  - a stalled transmitter is released; release() frees the radio at once
//  - millis() wraparound

#include <cstdio>

#include "radio_arbiter.h"

using namespace esphome::tesla_ble_vehicle;

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                      \
  do {                                                                   \
    ++g_checks;                                                          \
    if (!(cond)) {                                                       \
      ++g_failures;                                                      \
      std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
    }                                                                    \
  } while (0)

static int car_a_tag, car_b_tag;
static const void *const A = &car_a_tag;
static const void *const B = &car_b_tag;

static void test_free_radio_is_granted_and_other_waits() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));
  CHECK(r.owner() == A);
  CHECK(!r.try_acquire(B, 1001));
  CHECK(r.owner() == A);
}

static void test_holder_keeps_radio_until_response_goes_quiet() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));
  r.on_tx(A, 1005);
  CHECK(r.try_acquire(A, 1010));  // second chunk of the same message
  r.on_tx(A, 1015);
  r.on_tx_done(A, 1015);
  CHECK(!r.try_acquire(B, 1100));  // A awaiting its response
  r.on_rx(A, 1200);
  r.on_rx(A, 1230);                // multi-notification response
  CHECK(!r.try_acquire(B, 1230 + RadioArbiter::RX_QUIET_MS - 1));
  CHECK(r.try_acquire(B, 1230 + RadioArbiter::RX_QUIET_MS));
  CHECK(r.owner() == B);
}

static void test_complete_frame_releases_immediately() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));
  r.on_tx_done(A, 1010);
  r.on_rx(A, 1100);
  CHECK(!r.try_acquire(B, 1101));  // partial response, gap shorter than fallback
  r.on_rx_complete(A, 1150);
  CHECK(r.try_acquire(B, 1150));   // no quiet window needed
}

static void test_no_response_releases_after_timeout() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));
  r.on_tx_done(A, 1010);
  CHECK(!r.try_acquire(B, 1010 + RadioArbiter::NO_RESPONSE_MS - 1));
  CHECK(r.try_acquire(B, 1010 + RadioArbiter::NO_RESPONSE_MS));
}

static void test_holder_chains_commands_when_nobody_waits() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));
  r.on_tx_done(A, 1010);
  r.on_rx(A, 1100);
  // Next command immediately (within the quiet window), nobody waiting
  CHECK(r.try_acquire(A, 1120));
  CHECK(r.owner() == A);
}

static void test_holder_yields_at_exchange_boundary_when_other_waits() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));
  r.on_tx_done(A, 1010);
  CHECK(!r.try_acquire(B, 1050));  // B starts waiting
  r.on_rx(A, 1100);
  // A's response is in; A wants to chain its next command but B is waiting
  CHECK(!r.try_acquire(A, 1110));
  CHECK(r.try_acquire(B, 1111));
  CHECK(r.owner() == B);
  // ...and A waits its turn in turn
  CHECK(!r.try_acquire(A, 1112));
}

static void test_last_holder_lets_waiter_go_first_on_free_radio() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));
  r.on_tx_done(A, 1010);
  CHECK(!r.try_acquire(B, 1020));  // B waiting
  r.on_rx(A, 1100);
  // Quiet window passes; radio is free but A (last holder) asks first
  CHECK(!r.try_acquire(A, 1100 + RadioArbiter::RX_QUIET_MS));
  CHECK(r.try_acquire(B, 1100 + RadioArbiter::RX_QUIET_MS + 1));
}

static void test_stale_waiter_does_not_block_holder() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));
  r.on_tx_done(A, 1010);
  CHECK(!r.try_acquire(B, 1020));  // B asked once, then went away
  r.on_rx(A, 1100);
  const uint32_t later = 1020 + RadioArbiter::WAITER_STALE_MS;
  CHECK(r.try_acquire(A, later));
}

static void test_stalled_transmitter_is_released() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));  // A never finishes sending (e.g. congested)
  CHECK(!r.try_acquire(B, 1000 + RadioArbiter::STALLED_TX_MS - 1));
  CHECK(r.try_acquire(B, 1000 + RadioArbiter::STALLED_TX_MS));
}

static void test_release_frees_radio_immediately() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));
  r.release(A);
  CHECK(r.owner() == nullptr);
  CHECK(r.try_acquire(B, 1001));
}

static void test_rx_for_non_owner_is_ignored() {
  RadioArbiter r;
  CHECK(r.try_acquire(A, 1000));
  r.on_tx_done(A, 1010);
  r.on_rx(B, 1020);  // stray notification from the other car
  CHECK(!r.try_acquire(B, 1020 + RadioArbiter::RX_QUIET_MS));
}

static void test_millis_wraparound() {
  RadioArbiter r;
  const uint32_t t0 = 0xFFFFFF00u;
  CHECK(r.try_acquire(A, t0));
  r.on_tx_done(A, t0);
  r.on_rx(A, t0 + 10);
  CHECK(!r.try_acquire(B, t0 + 10 + RadioArbiter::RX_QUIET_MS - 1));
  CHECK(r.try_acquire(B, t0 + 10 + RadioArbiter::RX_QUIET_MS));  // wraps past 0
}

int main() {
  std::printf("RadioArbiter\n");
  test_free_radio_is_granted_and_other_waits();
  test_holder_keeps_radio_until_response_goes_quiet();
  test_complete_frame_releases_immediately();
  test_no_response_releases_after_timeout();
  test_holder_chains_commands_when_nobody_waits();
  test_holder_yields_at_exchange_boundary_when_other_waits();
  test_last_holder_lets_waiter_go_first_on_free_radio();
  test_stale_waiter_does_not_block_holder();
  test_stalled_transmitter_is_released();
  test_release_frees_radio_immediately();
  test_rx_for_non_owner_is_ignored();
  test_millis_wraparound();
  if (g_failures) {
    std::printf("FAILED: %d of %d checks\n", g_failures, g_checks);
    return 1;
  }
  std::printf("OK: %d checks passed\n", g_checks);
  return 0;
}
