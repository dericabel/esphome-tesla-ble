#pragma once

#include "adapters.h"
#include "radio_arbiter.h"
#include "write_retry_policy.h"
#include <esphome/components/ble_client/ble_client.h>
#include <esphome/core/log.h>
#include <vector>
#include <queue>
#include <esp_gattc_api.h>

namespace esphome {
namespace tesla_ble_vehicle {

class TeslaBLEVehicle; // Forward declaration

struct BLETXChunk {
    std::vector<uint8_t> data;
    esp_gatt_write_type_t write_type;
    esp_gatt_auth_req_t auth_req;

    BLETXChunk(std::vector<uint8_t> d, esp_gatt_write_type_t wt, esp_gatt_auth_req_t ar)
        : data(std::move(d)), write_type(wt), auth_req(ar) {}
};

class BleAdapterImpl : public TeslaBLE::BleAdapter {
public:
    explicit BleAdapterImpl(TeslaBLEVehicle* parent);

    void connect(const std::string& address) override;
    void disconnect() override;
    bool write(const std::vector<uint8_t>& data) override;

    // Custom method to be called by TeslaBLEVehicle loop
    void process_write_queue();
    
    // Clear queues (on disconnect)
    void clear_queues();

    // Flow control, fed from the GATTC event handler. With several vehicles on
    // one board the links share the controller's buffers; unpaced writes get
    // "ATT fixed channel already congested, drop PDU" and a dropped chunk
    // corrupts the whole message. So keep one chunk in flight per connection and
    // only pop it once the stack reports it sent.
    void on_write_complete(esp_gatt_status_t status);
    void set_congested(bool congested) { congested_ = congested; }

    // A notification (response chunk) arrived for this vehicle. Tracks the
    // 2-byte big-endian length prefix so the radio is released as soon as a
    // whole response frame is in.
    void on_rx(const uint8_t *data, size_t len);

    // Shared by every vehicle on this board: only one may have a
    // request/response exchange in flight at a time (see radio_arbiter.h)
    static RadioArbiter &radio_arbiter();

private:
    TeslaBLEVehicle* parent_;
    std::queue<BLETXChunk> write_queue_;
    WriteRetryPolicy write_retry_policy_;
    bool in_flight_{false};
    uint32_t in_flight_since_ms_{0};
    bool congested_{false};

    // RX frame tracking for the radio arbiter
    uint8_t rx_header_[2]{};
    size_t rx_header_len_{0};
    size_t rx_frame_expected_{0};
    size_t rx_frame_received_{0};
    uint32_t rx_last_ms_{0};
    void reset_rx_frame_() {
        rx_header_len_ = 0;
        rx_frame_expected_ = 0;
        rx_frame_received_ = 0;
    }

    // No WRITE_CHAR_EVT for this long: assume the chunk was lost and resend it
    static const uint32_t IN_FLIGHT_TIMEOUT_MS = 1000;

    static const size_t BLOCK_LENGTH = 18; // Safe BLE MTU chunk size
};

} // namespace tesla_ble_vehicle
} // namespace esphome
