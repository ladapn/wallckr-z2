#ifndef ZEPHYR_NUS_STREAM_H
#define ZEPHYR_NUS_STREAM_H

#include "IRobotIOStream.h"

#include <etl/circular_buffer.h>
#include <etl/vector.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/services/nus.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

/**
 * IRobotIOStream over the Nordic UART Service: ovladacka commands arrive on
 * the RX characteristic, telemetry packets leave as TX notifications.
 *
 * Received bytes are buffered for the control thread, which drains them with
 * available()/read(); each arrival also posts an event so the thread wakes up.
 *
 * Written bytes are collected, and flush() moves them to a backlog that a
 * work item sends as few notifications as the connection's payload allows.
 * The control thread calls flush() at the end of every wake, so with a
 * negotiated MTU a whole tick's telemetry leaves as one notification.
 * ovladacka parses a byte stream, so packet boundaries need not match
 * notifications. Data is dropped while no phone is subscribed.
 *
 * Notifications are sent from the system workqueue, never from the control
 * thread: from any other thread, the Bluetooth host waits without a timeout
 * for a free ATT buffer, which on a stalled link would stop the control loop
 * until the connection times out. On the system workqueue it fails at once
 * instead; the unsent bytes stay in the backlog and the work item tries
 * again shortly. Once the backlog is full, new flushes are dropped whole
 * (telemetry is lossy anyway): dropping the oldest bytes instead would cut
 * packets in half for ovladacka's parser.
 */
class ZephyrNusStream : public IRobotIOStream {
    // ovladacka commands are 3 bytes; this holds a burst of them. When full,
    // the oldest bytes are overwritten and the parser resynchronizes.
    static constexpr size_t RX_BUFFER_SIZE = 64;
    // Largest notification payload: the 247-byte ATT MTU prj.conf allows,
    // less the 3-byte notification header.
    static constexpr size_t TX_BUFFER_SIZE = 244;
    // Payload of the default 23-byte ATT MTU, until the phone negotiates more.
    static constexpr uint16_t DEFAULT_PAYLOAD = 20;

    k_event& events;
    uint32_t command_event;
    uint32_t link_lost_event;

    // Guards rx_buffer between the Bluetooth RX thread (on_received) and the
    // control thread. Both are threads, so a mutex suffices and, unlike a
    // spinlock, never masks interrupts (which would delay the ultrasonic echo
    // timestamps).
    k_mutex rx_lock { };
    etl::circular_buffer<uint8_t, RX_BUFFER_SIZE> rx_buffer;
    atomic_t notifications_enabled = ATOMIC_INIT(0);
    bt_nus_cb nus_callbacks { };

    // Two full notifications: room for a tick's telemetry while the previous
    // one waits for an ATT buffer.
    static constexpr size_t BACKLOG_SIZE = 2 * TX_BUFFER_SIZE;

    // Only touched by the control thread (write() and flush()).
    etl::vector<uint8_t, TX_BUFFER_SIZE> tx_buffer;
    size_t dropped_bytes = 0;
    // Bytes handed from flush() to send_work. Guarded by tx_lock, a mutex for
    // the same reason as rx_lock. It's never held while sending, and only
    // for short copies, because the system workqueue may wait on it: flush()
    // only adds at the back and only send_work removes from the front.
    k_mutex tx_lock { };
    etl::circular_buffer<uint8_t, BACKLOG_SIZE> backlog;
    // The work item, with the stream it belongs to: a standard-layout
    // struct, so the handler can find it with CONTAINER_OF. Delayable, so a
    // send that finds the ATT pool full can try again shortly.
    struct SendWork {
        k_work_delayable work;
        ZephyrNusStream* stream;
    } send_work { };
    // Notification payload the current connection allows, set from the
    // Bluetooth thread when the ATT MTU changes.
    atomic_t max_payload = ATOMIC_INIT(DEFAULT_PAYLOAD);
    bt_gatt_cb gatt_callbacks { };

    static void on_received(bt_conn* conn, const void* data, uint16_t length, void* context);
    static void on_notifications_changed(bool enabled, void* context);
    static void on_mtu_updated(bt_conn* conn, uint16_t tx, uint16_t rx);
    static void on_send_work(k_work* work);

public:
    /**
     * @param[in] events event object the control thread waits on
     * @param[in] command_event event bit posted whenever bytes arrive
     * @param[in] link_lost_event event bit posted when the connection drops
     */
    ZephyrNusStream(k_event& events, uint32_t command_event, uint32_t link_lost_event)
        : events(events)
        , command_event(command_event)
        , link_lost_event(link_lost_event)
    {
    }

    /**
     * Enable Bluetooth, register the NUS callbacks and start advertising as
     * CONFIG_BT_DEVICE_NAME. Advertising restarts after every disconnect.
     * @return 0 on success, a negative errno otherwise
     */
    int init();

    int available() override;

    /**
     * @return the next received byte, or -1 if there is none (as Arduino's
     * Stream::read(), which v1 used)
     */
    int read() override;

    size_t write(uint8_t c) override;

    /**
     * Queue data for sending; flushes the queued data first if data would
     * not fit.
     * @return data.size() once queued, 0 if nobody is subscribed or data is
     * longer than the largest notification (the data is dropped)
     */
    size_t write(etl::span<const uint8_t> data) override;

    /**
     * Move the queued data to the backlog and have the system workqueue send
     * it; never blocks on the Bluetooth stack. Called by the control thread
     * at the end of every wake.
     * @return true if the data was handed over or nothing was queued; false
     * if it was dropped (nobody subscribed, or the backlog is full)
     */
    bool flush();

    /**
     * The connection dropped: fall back to the default notification payload
     * for the next one, and tell the control thread.
     */
    void on_disconnected()
    {
        atomic_set(&max_payload, DEFAULT_PAYLOAD);
        k_event_post(&events, link_lost_event);
    }
};

#endif // ZEPHYR_NUS_STREAM_H
