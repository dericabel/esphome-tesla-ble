// Behavioural tests for TxQueue (components/tesla_ble_vehicle/tx_queue.h). No
// ESPHome or tesla-ble dependency - builds with a plain C++ compiler:
// make test-cpp  (or just  make test).
//
// The tesla-ble library signs each command with a 5 s expiry and, when no
// response comes within 1 s, writes a freshly signed copy. A copy still queued
// behind the radio arbiter or a write backoff then went out late and the car
// rejected it with ERROR_TIME_EXPIRED, forcing a session reset.
//
// Scenarios covered:
//  - a message is split into chunks without losing or reordering bytes
//  - a new message replaces an older one that has not started transmitting
//  - a message that has started is finished, with the new one queued behind
//  - after a message completes, the next one can be superseded again
//  - repeated retries while the radio is blocked leave only the newest copy
//  - a persistently failing chunk drops the rest of its message only
//  - clear() forgets everything

#include <cstdio>
#include <vector>

#include "tx_queue.h"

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

static std::vector<uint8_t> message(uint8_t tag, size_t len) {
  std::vector<uint8_t> m(len);
  for (size_t i = 0; i < len; ++i) {
    m[i] = static_cast<uint8_t>(tag + i);
  }
  return m;
}

// Send everything left in the queue, as the adapter would, and return it.
static std::vector<uint8_t> drain(TxQueue &q) {
  std::vector<uint8_t> out;
  while (!q.empty()) {
    q.mark_head_started();
    out.insert(out.end(), q.front().begin(), q.front().end());
    q.pop_front();
  }
  return out;
}

static void test_message_is_chunked_in_order() {
  TxQueue q;
  const auto m = message(0x10, 40);
  CHECK(q.push_message(m, 18) == 0);
  CHECK(q.size() == 3);  // 18 + 18 + 4
  CHECK(q.front().size() == 18);
  CHECK(drain(q) == m);
  CHECK(q.empty());
}

static void test_new_message_supersedes_unstarted_one() {
  TxQueue q;
  q.push_message(message(0x10, 40), 18);
  // The library retries before anything went out: the first copy is obsolete.
  const auto retry = message(0x80, 40);
  CHECK(q.push_message(retry, 18) == 1);
  CHECK(q.size() == 3);
  CHECK(drain(q) == retry);
}

static void test_started_message_is_finished_first() {
  TxQueue q;
  const auto first = message(0x10, 40);
  q.push_message(first, 18);
  q.mark_head_started();  // first chunk handed to the BLE stack
  q.pop_front();          // and confirmed
  CHECK(q.head_started());

  // A new message must not cut the frame on the air short.
  const auto second = message(0x80, 20);
  CHECK(q.push_message(second, 18) == 0);
  CHECK(q.size() == 2 + 2);  // rest of first (18 + 4) + second (18 + 2)

  std::vector<uint8_t> expected(first.begin() + 18, first.end());
  expected.insert(expected.end(), second.begin(), second.end());
  CHECK(drain(q) == expected);
}

static void test_started_head_is_kept_but_queued_followers_are_dropped() {
  TxQueue q;
  const auto first = message(0x10, 40);
  q.push_message(first, 18);
  q.mark_head_started();  // in flight, not yet confirmed

  // Started head stays; an unstarted follower is replaced by the newer one.
  CHECK(q.push_message(message(0x40, 10), 18) == 0);
  const auto newest = message(0x80, 10);
  CHECK(q.push_message(newest, 18) == 1);

  std::vector<uint8_t> expected = first;
  expected.insert(expected.end(), newest.begin(), newest.end());
  CHECK(drain(q) == expected);
}

static void test_next_message_is_unstarted_after_completion() {
  TxQueue q;
  q.push_message(message(0x10, 18), 18);  // exactly one chunk
  q.mark_head_started();
  q.pop_front();
  CHECK(q.empty());
  CHECK(!q.head_started());

  q.push_message(message(0x40, 18), 18);
  CHECK(!q.head_started());
  // Never touched, so a retry replaces it.
  CHECK(q.push_message(message(0x80, 18), 18) == 1);
  CHECK(q.size() == 1);
}

static void test_retries_while_radio_blocked_leave_newest_copy() {
  // The other car holds the radio; the library retries at 1 s, then with
  // backoff. Only the latest signature should ever reach the car.
  TxQueue q;
  q.push_message(message(0x10, 40), 18);
  size_t superseded = 0;
  for (uint8_t retry = 1; retry <= 5; ++retry) {
    superseded += q.push_message(message(static_cast<uint8_t>(0x10 + retry * 0x20), 40), 18);
  }
  CHECK(superseded == 5);
  CHECK(q.size() == 3);
  CHECK(drain(q) == message(0x10 + 5 * 0x20, 40));
}

static void test_drop_head_message_leaves_the_next_one() {
  TxQueue q;
  q.push_message(message(0x10, 40), 18);
  q.mark_head_started();
  q.pop_front();
  const auto next = message(0x80, 20);
  q.push_message(next, 18);  // kept: head has started

  // The head's remaining chunk keeps failing: drop what is left of it only.
  CHECK(q.drop_head_message() == 2);
  CHECK(!q.head_started());
  CHECK(drain(q) == next);
  CHECK(q.drop_head_message() == 0);
}

static void test_clear_forgets_everything() {
  TxQueue q;
  q.push_message(message(0x10, 40), 18);
  q.mark_head_started();
  q.clear();
  CHECK(q.empty());
  CHECK(!q.head_started());
  // Nothing is in flight any more: a new message is not held behind anything.
  q.push_message(message(0x40, 10), 18);
  CHECK(q.push_message(message(0x80, 10), 18) == 1);
}

static void test_empty_queue_is_safe() {
  TxQueue q;
  q.pop_front();
  q.mark_head_started();
  CHECK(!q.head_started());
  CHECK(q.drop_head_message() == 0);
  CHECK(q.push_message(message(0x10, 0), 18) == 0);
  CHECK(q.empty());
}

int main() {
  test_message_is_chunked_in_order();
  test_new_message_supersedes_unstarted_one();
  test_started_message_is_finished_first();
  test_started_head_is_kept_but_queued_followers_are_dropped();
  test_next_message_is_unstarted_after_completion();
  test_retries_while_radio_blocked_leave_newest_copy();
  test_drop_head_message_leaves_the_next_one();
  test_clear_forgets_everything();
  test_empty_queue_is_safe();

  if (g_failures > 0) {
    std::printf("FAILED: %d/%d checks\n", g_failures, g_checks);
    return 1;
  }
  std::printf("OK: %d checks passed\n", g_checks);
  return 0;
}
