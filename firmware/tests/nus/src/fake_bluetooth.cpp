#include "fake_bluetooth.h"

#include <zephyr/bluetooth/bluetooth.h>

FakeBluetooth fake_bt;

// The stack functions ZephyrNusStream calls (bt_nus_cb_register() and
// bt_nus_send() are inline wrappers of the bt_nus_inst_* ones).
extern "C" {

int bt_nus_inst_cb_register(struct bt_nus_inst*, struct bt_nus_cb* cb, void* ctx)
{
    cb->ctx = ctx;
    fake_bt.nus_callbacks = cb;
    return 0;
}

int bt_nus_inst_send(struct bt_conn*, struct bt_nus_inst*, const void* data, uint16_t len)
{
    fake_bt.send_attempts++;
    if (fake_bt.fail_all || fake_bt.failures_left > 0) {
        if (fake_bt.failures_left > 0) {
            fake_bt.failures_left--;
        }
        // What the stack returns on the system workqueue when the ATT pool
        // is empty.
        return -ENOMEM;
    }
    auto* bytes = static_cast<const uint8_t*>(data);
    fake_bt.sent.insert(fake_bt.sent.end(), bytes, bytes + len);
    fake_bt.notification_sizes.push_back(len);
    return 0;
}

int bt_enable(bt_ready_cb_t)
{
    fake_bt.enables++;
    return 0;
}

int bt_le_adv_start(const struct bt_le_adv_param*, const struct bt_data*, size_t, const struct bt_data*, size_t)
{
    fake_bt.advertising_starts++;
    return 0;
}

void bt_gatt_cb_register(struct bt_gatt_cb* cb)
{
    fake_bt.gatt_callbacks = cb;
}
}
