#include "ZephyrNusStream.h"

#include <etl/array.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(wallckr);

namespace {

// How soon a send that found the ATT pool full tries again; the Bluetooth TX
// processor runs in between and frees buffers.
constexpr k_timeout_t SEND_RETRY_DELAY = K_MSEC(10);

const etl::array<bt_data, 2> advertising_data {
    bt_data BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    bt_data BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

const etl::array<bt_data, 1> scan_response_data {
    bt_data BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_SRV_VAL),
};

void start_advertising(k_work*)
{
    if (int ret = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, advertising_data.data(), advertising_data.size(),
            scan_response_data.data(), scan_response_data.size())) {
        LOG_ERR("BLE: advertising failed to start (%d)", ret);
        return;
    }
    LOG_INF("BLE: advertising as \"%s\"", CONFIG_BT_DEVICE_NAME);
}

K_WORK_DEFINE(advertising_work, start_advertising);

// The stream that the GATT MTU callback, which has no context pointer,
// reports to. There is one NUS stream.
ZephyrNusStream* mtu_listener = nullptr;

void on_connected(bt_conn*, uint8_t error)
{
    if (error) {
        LOG_WRN("BLE: connection failed (0x%02x)", error);
        return;
    }
    LOG_INF("BLE: connected");
}

void on_disconnected(bt_conn*, uint8_t reason)
{
    LOG_INF("BLE: disconnected (0x%02x)", reason);
    // The next connection starts at the default ATT MTU again.
    if (mtu_listener) {
        mtu_listener->reset_max_payload();
    }
}

// Advertising stops on connection; restart it once the connection object is
// free again, as the Zephyr samples do.
void on_recycled()
{
    k_work_submit(&advertising_work);
}

BT_CONN_CB_DEFINE(connection_callbacks) = {
    .connected = on_connected,
    .disconnected = on_disconnected,
    .recycled = on_recycled,
};

} // namespace

void ZephyrNusStream::on_received(bt_conn*, const void* data, uint16_t length, void* context)
{
    auto* stream = static_cast<ZephyrNusStream*>(context);
    etl::span<const uint8_t> bytes(static_cast<const uint8_t*>(data), length);

    k_mutex_lock(&stream->rx_lock, K_FOREVER);
    for (auto byte : bytes) {
        stream->rx_buffer.push(byte);
    }
    k_mutex_unlock(&stream->rx_lock);

    k_event_post(&stream->events, stream->command_event);
}

void ZephyrNusStream::on_notifications_changed(bool enabled, void* context)
{
    auto* stream = static_cast<ZephyrNusStream*>(context);
    atomic_set(&stream->notifications_enabled, enabled ? 1 : 0);
    LOG_INF("BLE: telemetry %s", enabled ? "on" : "off");
    if (!enabled) {
        // Have the work item, the only one that removes from the backlog,
        // discard what's left rather than send it to the next subscriber.
        k_work_reschedule(&stream->send_work.work, K_NO_WAIT);
    }
}

void ZephyrNusStream::on_mtu_updated(bt_conn*, uint16_t tx, uint16_t)
{
    // A notification carries ATT MTU - 3 bytes; never more than tx_buffer.
    constexpr uint16_t NOTIFICATION_HEADER = 3;
    uint16_t payload = tx > NOTIFICATION_HEADER ? tx - NOTIFICATION_HEADER : DEFAULT_PAYLOAD;
    if (payload > TX_BUFFER_SIZE) {
        payload = TX_BUFFER_SIZE;
    }
    if (mtu_listener) {
        atomic_set(&mtu_listener->max_payload, payload);
    }
    LOG_INF("BLE: notification payload %u bytes", payload);
}

void ZephyrNusStream::on_send_work(k_work* work)
{
    auto* stream = CONTAINER_OF(k_work_delayable_from_work(work), SendWork, work)->stream;
    auto& backlog = stream->backlog;

    if (!atomic_get(&stream->notifications_enabled)) {
        k_mutex_lock(&stream->tx_lock, K_FOREVER);
        backlog.clear();
        k_mutex_unlock(&stream->tx_lock);
        return;
    }

    etl::array<uint8_t, TX_BUFFER_SIZE> chunk;
    for (;;) {
        // Copy the next notification's worth under the lock, but send without
        // it, so flush() never waits on the Bluetooth stack.
        auto limit = static_cast<size_t>(atomic_get(&stream->max_payload));
        k_mutex_lock(&stream->tx_lock, K_FOREVER);
        size_t length = backlog.size() < limit ? backlog.size() : limit;
        auto byte = backlog.begin();
        for (size_t i = 0; i < length; i++, ++byte) {
            chunk[i] = *byte;
        }
        k_mutex_unlock(&stream->tx_lock);

        if (length == 0) {
            return;
        }
        // NULL: notify every subscribed connection; there is at most one. On
        // the system workqueue this doesn't wait for a buffer, it fails; the
        // bytes stay in the backlog for a retry. (With NULL the error code
        // doesn't tell a full pool from no connection.)
        if (int ret = bt_nus_send(nullptr, chunk.data(), static_cast<uint16_t>(length))) {
            LOG_DBG("BLE: notification not sent (%d), retrying", ret);
            k_work_schedule(&stream->send_work.work, SEND_RETRY_DELAY);
            return;
        }

        k_mutex_lock(&stream->tx_lock, K_FOREVER);
        backlog.pop(length);
        k_mutex_unlock(&stream->tx_lock);
    }
}

int ZephyrNusStream::init()
{
    k_mutex_init(&rx_lock);
    k_mutex_init(&tx_lock);
    send_work.stream = this;
    k_work_init_delayable(&send_work.work, on_send_work);

    mtu_listener = this;
    gatt_callbacks.att_mtu_updated = on_mtu_updated;
    bt_gatt_cb_register(&gatt_callbacks);

    nus_callbacks.notif_enabled = on_notifications_changed;
    nus_callbacks.received = on_received;
    if (int ret = bt_nus_cb_register(&nus_callbacks, this)) {
        return ret;
    }
    if (int ret = bt_enable(nullptr)) {
        return ret;
    }
    k_work_submit(&advertising_work);
    return 0;
}

int ZephyrNusStream::available()
{
    k_mutex_lock(&rx_lock, K_FOREVER);
    auto count = static_cast<int>(rx_buffer.size());
    k_mutex_unlock(&rx_lock);
    return count;
}

int ZephyrNusStream::read()
{
    int byte = -1;

    k_mutex_lock(&rx_lock, K_FOREVER);
    if (!rx_buffer.empty()) {
        byte = rx_buffer.front();
        rx_buffer.pop();
    }
    k_mutex_unlock(&rx_lock);

    return byte;
}

size_t ZephyrNusStream::write(uint8_t c)
{
    return write(etl::span<const uint8_t>(&c, 1));
}

size_t ZephyrNusStream::write(etl::span<const uint8_t> data)
{
    if (data.empty()) {
        return 0;
    }
    if (!atomic_get(&notifications_enabled)) {
        tx_buffer.clear();
        return 0;
    }

    if (data.size() > TX_BUFFER_SIZE) {
        // Too long for any notification. Telemetry packets are 10 and 16
        // bytes.
        return 0;
    }
    if (tx_buffer.size() + data.size() > TX_BUFFER_SIZE) {
        flush();
    }

    tx_buffer.insert(tx_buffer.end(), data.begin(), data.end());
    return data.size();
}

bool ZephyrNusStream::flush()
{
    if (tx_buffer.empty()) {
        return true;
    }

    if (!atomic_get(&notifications_enabled)) {
        if (dropped_bytes > 0) {
            LOG_INF("BLE: telemetry off, %u bytes dropped", static_cast<unsigned int>(dropped_bytes));
            dropped_bytes = 0;
        }
        tx_buffer.clear();
        return false;
    }

    bool handed_over = false;
    k_mutex_lock(&tx_lock, K_FOREVER);
    if (backlog.available() >= tx_buffer.size()) {
        backlog.push(tx_buffer.begin(), tx_buffer.end());
        handed_over = true;
    }
    k_mutex_unlock(&tx_lock);

    // Log when dropping starts and stops, not on every tick.
    if (handed_over) {
        if (dropped_bytes > 0) {
            LOG_INF("BLE: telemetry resumed, %u bytes dropped", static_cast<unsigned int>(dropped_bytes));
            dropped_bytes = 0;
        }
    } else {
        if (dropped_bytes == 0) {
            LOG_WRN("BLE: telemetry backlog full, dropping");
        }
        dropped_bytes += tx_buffer.size();
    }
    tx_buffer.clear();

    // Run it now, also when dropping, even if a retry is already scheduled.
    k_work_reschedule(&send_work.work, K_NO_WAIT);
    return handed_over;
}
