#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace esphome {
namespace tesla_ble_vehicle {

// Outgoing BLE traffic for one vehicle: whole messages from the tesla-ble
// library, split into GATT-sized chunks, sent head first.
//
// Why the queue tracks message boundaries: the library signs every command
// with a 5 s expiry and, when no response arrives within 1 s, builds and signs
// a fresh copy and writes it again. It cannot withdraw the copy it already
// handed over. If that first copy is still waiting here (for the radio
// arbiter, a write confirmation or a retry backoff), both copies go out and
// the stale one can reach the car after it expired. The car answers
// ERROR_TIME_EXPIRED, the library resets the session and resyncs, which adds
// more traffic to the same queue.
//
// The library works one command at a time and only writes again once the
// previous message was answered (so it went out) or abandoned. So when a new
// message arrives, any older message that has not started transmitting is
// obsolete and is dropped. A message that has started is never cut short: the
// vehicle reassembles frames by their 2-byte length prefix, so a truncated
// frame would also swallow the start of the next one.
//
// Pure logic with no ESPHome or ESP-IDF dependency so it can be unit-tested in
// isolation (see tests/test_tx_queue.cpp).
class TxQueue {
 public:
  // Queue `message` as chunks of at most `chunk_len` bytes, first dropping
  // every queued message that has not started transmitting. Returns how many
  // messages were dropped that way.
  size_t push_message(const std::vector<uint8_t> &message, size_t chunk_len) {
    const size_t superseded = drop_unstarted_();
    if (chunk_len == 0) {
      return superseded;
    }
    const uint32_t id = next_message_id_++;
    for (size_t i = 0; i < message.size(); i += chunk_len) {
      const size_t len = std::min(chunk_len, message.size() - i);
      chunks_.push_back(Chunk{std::vector<uint8_t>(message.begin() + i, message.begin() + i + len), id});
    }
    return superseded;
  }

  bool empty() const { return chunks_.empty(); }
  size_t size() const { return chunks_.size(); }

  // The chunk to send next. Only valid when !empty(). Non-const because the
  // ESP-IDF write call takes a non-const buffer.
  std::vector<uint8_t> &front() { return chunks_.front().data; }
  const std::vector<uint8_t> &front() const { return chunks_.front().data; }

  // The head chunk was handed to the BLE stack: from now on its message is on
  // the air and must be completed, not dropped.
  void mark_head_started() {
    if (!chunks_.empty()) {
      head_started_ = true;
    }
  }

  // Whether the head message has started transmitting.
  bool head_started() const { return head_started_ && !chunks_.empty(); }

  // The head chunk was confirmed sent: remove it. When that was the last chunk
  // of its message, the next message has not started yet.
  void pop_front() {
    if (chunks_.empty()) {
      return;
    }
    const uint32_t id = chunks_.front().message_id;
    chunks_.pop_front();
    head_started_ = head_started_ && !chunks_.empty() && chunks_.front().message_id == id;
  }

  // Drop whatever is left of the head message (e.g. a chunk that keeps
  // failing). Returns how many chunks were dropped.
  size_t drop_head_message() {
    if (chunks_.empty()) {
      return 0;
    }
    const uint32_t id = chunks_.front().message_id;
    size_t dropped = 0;
    while (!chunks_.empty() && chunks_.front().message_id == id) {
      chunks_.pop_front();
      ++dropped;
    }
    head_started_ = false;
    return dropped;
  }

  // Forget everything, e.g. on disconnect.
  void clear() {
    chunks_.clear();
    head_started_ = false;
  }

 private:
  struct Chunk {
    std::vector<uint8_t> data;
    uint32_t message_id;
  };

  // Drop every message except a head message that has already started.
  size_t drop_unstarted_() {
    if (chunks_.empty()) {
      return 0;
    }
    const bool keep_head = head_started_;
    const uint32_t head_id = chunks_.front().message_id;
    size_t messages = 0;
    bool have_last = false;
    uint32_t last_id = 0;
    auto it = chunks_.begin();
    while (it != chunks_.end()) {
      if (keep_head && it->message_id == head_id) {
        ++it;
        continue;
      }
      if (!have_last || it->message_id != last_id) {
        ++messages;
        last_id = it->message_id;
        have_last = true;
      }
      it = chunks_.erase(it);
    }
    if (!keep_head) {
      head_started_ = false;
    }
    return messages;
  }

  std::deque<Chunk> chunks_;
  uint32_t next_message_id_{0};
  bool head_started_{false};
};

}  // namespace tesla_ble_vehicle
}  // namespace esphome
