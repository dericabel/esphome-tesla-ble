#include "ble_adapter_impl.h"
#include "storage_adapter_impl.h"
#include "tesla_ble_vehicle.h"
#include <esphome/core/log.h>
#include <tb_utils.h>
#include <algorithm>

namespace esphome {
namespace tesla_ble_vehicle {

static const char *ADAPTER_TAG = "tesla_ble_adapters";

// --- BleAdapterImpl ---

BleAdapterImpl::BleAdapterImpl(TeslaBLEVehicle* parent) : parent_(parent) {}

void BleAdapterImpl::connect(const std::string& address) {
    // ESPHome handles connection
}

void BleAdapterImpl::disconnect() {
    if (parent_) {
        parent_->parent()->disconnect();
    }
}

bool BleAdapterImpl::write(const std::vector<uint8_t>& data) {
    if (!parent_->is_connected()) return false;
    
    ESP_LOGV(ADAPTER_TAG, "BLE TX: %s", TeslaBLE::format_hex(data.data(), data.size()).c_str());

    // The library only writes again once its previous message was answered or
    // abandoned, so a queued message that has not started is obsolete. Sending
    // it late would only earn an ERROR_TIME_EXPIRED and a session reset.
    const size_t superseded = tx_queue_.push_message(data, BLOCK_LENGTH);
    if (superseded > 0) {
        ESP_LOGI(ADAPTER_TAG, "Dropped %u superseded unsent message(s)", (unsigned) superseded);
        // Failure history belonged to the dropped head chunk, not the new one
        if (!tx_queue_.head_started()) write_retry_policy_.reset();
    }

    return true;
}

RadioArbiter &BleAdapterImpl::radio_arbiter() {
    // Deliberately shared by every vehicle on this board
    static RadioArbiter arbiter;
    return arbiter;
}

void BleAdapterImpl::process_write_queue() {
    if (tx_queue_.empty()) {
        // Whole message sent: hold the radio only until the response arrives
        radio_arbiter().on_tx_done(this, millis());
        return;
    }
    if (!parent_->is_connected()) return;
    if (congested_) return;

    if (in_flight_) {
        if (millis() - in_flight_since_ms_ < IN_FLIGHT_TIMEOUT_MS) return;
        // Never heard back about the head chunk; retry it (with backoff)
        ESP_LOGW(ADAPTER_TAG, "BLE write not confirmed after %u ms, resending",
                 (unsigned) IN_FLIGHT_TIMEOUT_MS);
        in_flight_ = false;
        write_retry_policy_.on_failure(millis());
    }

    // Back off a failing chunk instead of retrying every loop() iteration,
    // and drop it after repeated failures so it cannot block newer traffic.
    switch (write_retry_policy_.next_action(millis())) {
        case WriteAttemptDecision::WAIT:
            return;
        case WriteAttemptDecision::DROP: {
            // The frame is broken either way; sending its tail would only be
            // misread as the start of the next one
            const size_t dropped = tx_queue_.drop_head_message();
            ESP_LOGE(ADAPTER_TAG, "Dropping rest of TX message after %u consecutive failures (%u chunks)",
                     (unsigned) WriteRetryPolicy::MAX_CONSECUTIVE_FAILURES, (unsigned) dropped);
            write_retry_policy_.on_drop();
            return;
        }
        case WriteAttemptDecision::ATTEMPT:
            break;
    }

    std::vector<uint8_t>& chunk = tx_queue_.front();

    auto* client = parent_->parent();
    int gattc_if = client->get_gattc_if();
    uint16_t conn_id = client->get_conn_id();
    uint16_t handle = parent_->get_write_handle(); // Need public getter on Vehicle

    if (handle == 0) {
        // Not ready
        return;
    }

    // Another vehicle's exchange is on the air: keep this chunk queued
    if (!radio_arbiter().try_acquire(this, millis())) return;

    esp_err_t err = esp_ble_gattc_write_char(
        gattc_if, conn_id, handle,
        chunk.size(), chunk.data(),
        ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE
    );

    if (err == ESP_OK) {
        // Keep the chunk queued until WRITE_CHAR_EVT confirms it went out. Its
        // message is now on the air: it must be finished, never superseded.
        in_flight_ = true;
        in_flight_since_ms_ = millis();
        tx_queue_.mark_head_started();
    } else {
        write_retry_policy_.on_failure(millis());
        ESP_LOGW(ADAPTER_TAG, "BLE write failed: %s", esp_err_to_name(err));
    }
}

void BleAdapterImpl::on_write_complete(esp_gatt_status_t status) {
    if (!in_flight_) return;
    in_flight_ = false;

    if (status == ESP_GATT_OK) {
        write_retry_policy_.on_success(millis());
        tx_queue_.pop_front();
        radio_arbiter().on_tx(this, millis());
        if (tx_queue_.empty()) radio_arbiter().on_tx_done(this, millis());
        return;
    }

    // Congested / internal error: the PDU was dropped before it was sent, so
    // resend the same chunk after the retry backoff rather than losing it.
    write_retry_policy_.on_failure(millis());
    ESP_LOGD(ADAPTER_TAG, "BLE write status %d, will resend chunk", (int) status);
}

void BleAdapterImpl::clear_queues() {
    tx_queue_.clear();
    write_retry_policy_.reset();
    in_flight_ = false;
    congested_ = false;
    radio_arbiter().release(this);
    reset_rx_frame_();
}

void BleAdapterImpl::on_rx(const uint8_t *data, size_t len) {
    const uint32_t now = millis();
    // A partial frame that went stale was lost; start over with this chunk
    if (rx_frame_received_ > 0 && now - rx_last_ms_ >= RadioArbiter::RX_QUIET_MS) {
        reset_rx_frame_();
    }
    rx_last_ms_ = now;
    rx_frame_received_ += len;

    for (size_t i = 0; i < len && rx_header_len_ < 2; ++i) {
        rx_header_[rx_header_len_++] = data[i];
        if (rx_header_len_ == 2) {
            rx_frame_expected_ = ((size_t(rx_header_[0]) << 8) | rx_header_[1]) + 2;
        }
    }

    if (rx_frame_expected_ > 0 && rx_frame_received_ >= rx_frame_expected_) {
        reset_rx_frame_();
        radio_arbiter().on_rx_complete(this, now);
    } else {
        radio_arbiter().on_rx(this, now);
    }
}

// --- StorageAdapterImpl ---

StorageAdapterImpl::StorageAdapterImpl(std::string nvs_namespace)
    : nvs_namespace_(std::move(nvs_namespace)), storage_handle_(0), initialized_(false) {}

StorageAdapterImpl::~StorageAdapterImpl() {
    if (storage_handle_ != 0) {
        nvs_close(storage_handle_);
    }
}

bool StorageAdapterImpl::initialize() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // Standard recovery for a changed/full NVS layout. Must not abort: a
        // failed erase would boot-loop the device. Degrading to no
        // persistence keeps the vehicle connection working; the component
        // already handles initialize() == false.
        ESP_LOGW(ADAPTER_TAG, "NVS needs erase (0x%x): erasing NVS partition", (int) err);
        esp_err_t erase_err = nvs_flash_erase();
        if (erase_err != ESP_OK) {
            ESP_LOGE(ADAPTER_TAG, "nvs_flash_erase failed: %s - continuing without persistence",
                     esp_err_to_name(erase_err));
            return false;
        }
        err = nvs_flash_init();
        if (err != ESP_OK) {
            ESP_LOGE(ADAPTER_TAG, "nvs_flash_init after erase failed: %s - continuing without persistence",
                     esp_err_to_name(err));
            return false;
        }
    }

    if (err != ESP_OK) {
        ESP_LOGE(ADAPTER_TAG, "nvs_flash_init failed: %s - continuing without persistence", esp_err_to_name(err));
        return false;
    }
    
    err = nvs_open(nvs_namespace_.c_str(), NVS_READWRITE, &storage_handle_);
    if (err != ESP_OK) return false;
    
    initialized_ = true;
    return true;
}

const char* StorageAdapterImpl::map_key(const std::string& key) {
    if (key == "session_vcsec") return "tk_vcsec";
    if (key == "session_infotainment") return "tk_infotainment";
    if (key == "private_key") return "private_key"; // Unchanged
    return nullptr;
}

bool StorageAdapterImpl::load(const std::string& key, std::vector<uint8_t>& buffer) {
    if (!initialized_) return false;
    
    const char* nvs_key = map_key(key);
    if (!nvs_key) return false;
    
    size_t required_size = 0;
    esp_err_t err = nvs_get_blob(storage_handle_, nvs_key, nullptr, &required_size);
    if (err != ESP_OK || required_size == 0) return false;
    
    buffer.resize(required_size);
    err = nvs_get_blob(storage_handle_, nvs_key, buffer.data(), &required_size);
    return err == ESP_OK;
}

bool StorageAdapterImpl::save(const std::string& key, const std::vector<uint8_t>& buffer) {
    if (!initialized_) return false;
    
    const char* nvs_key = map_key(key);
    if (!nvs_key) return false;
    
    esp_err_t err = nvs_set_blob(storage_handle_, nvs_key, buffer.data(), buffer.size());
    if (err != ESP_OK) return false;
    
    return nvs_commit(storage_handle_) == ESP_OK;
}

bool StorageAdapterImpl::remove(const std::string& key) {
    if (!initialized_) return false;
    
    const char* nvs_key = map_key(key);
    if (!nvs_key) return false;
    
    esp_err_t err = nvs_erase_key(storage_handle_, nvs_key);
    return (err == ESP_OK) && (nvs_commit(storage_handle_) == ESP_OK);
}

} // namespace tesla_ble_vehicle
} // namespace esphome
