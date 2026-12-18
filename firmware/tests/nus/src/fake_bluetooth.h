#ifndef FAKE_BLUETOOTH_H
#define FAKE_BLUETOOTH_H

#include <etl/vector.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/services/nus.h>

/**
 * Stand-in for the parts of the Bluetooth stack ZephyrNusStream uses:
 * records what it registers, advertising starts and NUS notifications, and
 * fails notifications on request.
 */
struct FakeBluetooth {
    bt_nus_cb* nus_callbacks = nullptr;
    bt_gatt_cb* gatt_callbacks = nullptr;
    unsigned int enables = 0;
    unsigned int advertising_starts = 0;

    // Every notification sent, in order, and the bytes they carried.
    etl::vector<uint16_t, 64> notification_sizes;
    etl::vector<uint8_t, 2048> sent;
    unsigned int send_attempts = 0;
    // Notifications to fail before sending succeeds again, or all of them.
    unsigned int failures_left = 0;
    bool fail_all = false;

    void reset_sends()
    {
        notification_sizes.clear();
        sent.clear();
        send_attempts = 0;
        failures_left = 0;
        fail_all = false;
    }

    // What the NUS service does when a phone writes or subscribes.
    void receive(const uint8_t* data, uint16_t length) const
    {
        nus_callbacks->received(nullptr, data, length, nus_callbacks->ctx);
    }

    void subscribe(bool enabled) const { nus_callbacks->notif_enabled(enabled, nus_callbacks->ctx); }

    void update_mtu(uint16_t mtu) const { gatt_callbacks->att_mtu_updated(nullptr, mtu, mtu); }
};

extern FakeBluetooth fake_bt;

#endif // FAKE_BLUETOOTH_H
