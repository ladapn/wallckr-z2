#include "ZephyrNusStream.h"
#include "fake_bluetooth.h"

#include <etl/array.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/logging/log.h>
#include <zephyr/ztest.h>

// The stream logs to the module firmware/main's main.cpp registers.
LOG_MODULE_REGISTER(wallckr, LOG_LEVEL_INF);

namespace {

constexpr uint32_t COMMAND_EVENT = BIT(1);
constexpr uint32_t LINK_LOST_EVENT = BIT(2);
// Payload sizes: the default 23-byte ATT MTU's, and the largest notification
// the stream sends (prj.conf's 247-byte MTU).
constexpr size_t DEFAULT_PAYLOAD = 20;
constexpr size_t MAX_PAYLOAD = 244;
// The telemetry packets a tick sends: status and sonar.
constexpr size_t STATUS_PACKET = 16;
constexpr size_t SONAR_PACKET = 10;

K_EVENT_DEFINE(control_events);

// One stream for the whole suite: its work item and the MTU callback's
// pointer to it must outlive every test.
ZephyrNusStream stream(control_events, COMMAND_EVENT, LINK_LOST_EVENT);

// Distinct bytes first, first + 1, ..., so order and boundaries show.
template <size_t N>
etl::array<uint8_t, N> bytes_from(uint8_t first)
{
    etl::array<uint8_t, N> data;
    for (size_t i = 0; i < N; i++) {
        data[i] = static_cast<uint8_t>(first + i);
    }
    return data;
}

template <size_t N>
size_t write(const etl::array<uint8_t, N>& data)
{
    return stream.write(etl::span<const uint8_t>(data.data(), data.size()));
}

// Let the system workqueue run work the stream submitted for now (not
// delayed retries): it has the test thread's cooperative priority, so a yield
// runs it to completion without simulated time passing.
void run_work()
{
    k_yield();
}

// Long enough for several 10 ms send retries.
void run_retries()
{
    k_sleep(K_MSEC(50));
}

// The sent bytes are exactly these arrays, back to back.
void assert_sent(const uint8_t* expected, size_t length)
{
    zassert_equal(fake_bt.sent.size(), length, "%u bytes sent, expected %u",
        static_cast<unsigned int>(fake_bt.sent.size()), static_cast<unsigned int>(length));
    zassert_mem_equal(fake_bt.sent.data(), expected, length);
}

void assert_notifications(const uint16_t* sizes, size_t count)
{
    zassert_equal(fake_bt.notification_sizes.size(), count, "%u notifications, expected %u",
        static_cast<unsigned int>(fake_bt.notification_sizes.size()), static_cast<unsigned int>(count));
    for (size_t i = 0; i < count; i++) {
        zassert_equal(fake_bt.notification_sizes[i], sizes[i], "notification %u", static_cast<unsigned int>(i));
    }
}

void* setup()
{
    zassert_ok(stream.init());
    return nullptr;
}

// Back to a phone that just subscribed on a new connection: nothing
// buffered or queued, default payload.
void before_each(void*)
{
    fake_bt.subscribe(false);
    stream.flush();
    run_work();
    // Bounded, so a stream that never empties fails the test instead of
    // hanging it.
    for (int i = 0; i < 128 && stream.read() >= 0; i++) { }
    zassert_equal(stream.available(), 0);
    // Resets the payload; the link-lost event it posts is cleared below.
    stream.on_disconnected();
    fake_bt.reset_sends();
    k_event_clear(&control_events, UINT32_MAX);
    fake_bt.subscribe(true);
}

} // namespace

ZTEST(nus_stream, test_init_enables_bluetooth_and_advertises)
{
    zassert_equal(fake_bt.enables, 1);
    zassert_not_null(fake_bt.nus_callbacks);
    zassert_not_null(fake_bt.gatt_callbacks);
    zassert_true(fake_bt.advertising_starts >= 1);
}

ZTEST(nus_stream, test_received_bytes_are_buffered_and_wake_the_control_thread)
{
    const uint8_t command[] = { ':', 'a', '!' };
    fake_bt.receive(command, sizeof(command));

    zassert_equal(k_event_wait(&control_events, COMMAND_EVENT, false, K_NO_WAIT), COMMAND_EVENT);
    zassert_equal(stream.available(), 3);
    zassert_equal(stream.read(), ':');
    zassert_equal(stream.read(), 'a');
    zassert_equal(stream.read(), '!');
    zassert_equal(stream.available(), 0);
    // As Arduino's Stream::read(), which v1 used.
    zassert_equal(stream.read(), -1);
}

ZTEST(nus_stream, test_full_receive_buffer_keeps_the_newest_bytes)
{
    // 70 bytes into the 64-byte buffer: the oldest 6 are overwritten, and
    // the ovladacka parser resynchronizes on the next ':'.
    auto burst = bytes_from<70>(0);
    fake_bt.receive(burst.data(), burst.size());

    zassert_equal(stream.available(), 64);
    zassert_equal(stream.read(), 6);
}

ZTEST(nus_stream, test_nothing_is_sent_without_a_subscriber)
{
    // Writes are refused, so there's nothing to flush.
    fake_bt.subscribe(false);
    zassert_equal(write(bytes_from<STATUS_PACKET>(1)), 0);
    zassert_true(stream.flush());

    // Data queued before the phone unsubscribed is dropped at the flush...
    fake_bt.subscribe(true);
    zassert_equal(write(bytes_from<STATUS_PACKET>(1)), STATUS_PACKET);
    fake_bt.subscribe(false);
    zassert_false(stream.flush());

    // ...so none of it reaches a phone that subscribes later.
    fake_bt.subscribe(true);
    zassert_true(stream.flush());
    run_retries();
    zassert_equal(fake_bt.send_attempts, 0);
}

ZTEST(nus_stream, test_flush_sends_a_tick_in_as_few_notifications_as_fit)
{
    auto status = bytes_from<STATUS_PACKET>(1);
    auto sonar = bytes_from<SONAR_PACKET>(1 + STATUS_PACKET);
    zassert_equal(write(status), STATUS_PACKET);
    zassert_equal(write(sonar), SONAR_PACKET);

    // Nothing leaves before the control thread flushes at the end of its wake.
    run_work();
    zassert_equal(fake_bt.send_attempts, 0);

    zassert_true(stream.flush());
    run_work();

    // 26 bytes in 20-byte notifications; ovladacka parses a byte stream, so
    // packet boundaries needn't match notifications.
    const uint16_t sizes[] = { DEFAULT_PAYLOAD, STATUS_PACKET + SONAR_PACKET - DEFAULT_PAYLOAD };
    assert_notifications(sizes, 2);
    auto expected = bytes_from<STATUS_PACKET + SONAR_PACKET>(1);
    assert_sent(expected.data(), expected.size());
}

ZTEST(nus_stream, test_negotiated_mtu_sends_a_tick_in_one_notification)
{
    fake_bt.update_mtu(247);
    write(bytes_from<STATUS_PACKET>(1));
    write(bytes_from<SONAR_PACKET>(1 + STATUS_PACKET));
    zassert_true(stream.flush());
    run_work();

    const uint16_t sizes[] = { STATUS_PACKET + SONAR_PACKET };
    assert_notifications(sizes, 1);
}

ZTEST(nus_stream, test_payload_follows_the_mtu_within_limits)
{
    // A larger MTU than prj.conf allows still sends at most 244 bytes...
    fake_bt.update_mtu(517);
    auto full = bytes_from<MAX_PAYLOAD>(0);
    write(full);
    write(bytes_from<1>(0));
    zassert_true(stream.flush());
    run_work();
    const uint16_t capped[] = { MAX_PAYLOAD, 1 };
    assert_notifications(capped, 2);

    // ...and one too small for a notification header falls back to the
    // default payload.
    fake_bt.reset_sends();
    fake_bt.update_mtu(3);
    write(bytes_from<STATUS_PACKET + SONAR_PACKET>(0));
    zassert_true(stream.flush());
    run_work();
    const uint16_t fallback[] = { DEFAULT_PAYLOAD, STATUS_PACKET + SONAR_PACKET - DEFAULT_PAYLOAD };
    assert_notifications(fallback, 2);
}

ZTEST(nus_stream, test_disconnect_tells_control_thread_resets_payload_and_restarts_advertising)
{
    fake_bt.update_mtu(247);
    unsigned int advertising_starts = fake_bt.advertising_starts;

    STRUCT_SECTION_FOREACH(bt_conn_cb, callbacks)
    {
        callbacks->disconnected(nullptr, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
        callbacks->recycled();
    }
    run_work();
    zassert_equal(fake_bt.advertising_starts, advertising_starts + 1);
    // The control thread is told, so it can stop the motor.
    zassert_equal(k_event_wait(&control_events, LINK_LOST_EVENT, false, K_NO_WAIT), LINK_LOST_EVENT);

    // The next connection starts at the default ATT MTU.
    write(bytes_from<STATUS_PACKET + SONAR_PACKET>(0));
    zassert_true(stream.flush());
    run_work();
    const uint16_t sizes[] = { DEFAULT_PAYLOAD, STATUS_PACKET + SONAR_PACKET - DEFAULT_PAYLOAD };
    assert_notifications(sizes, 2);
}

ZTEST(nus_stream, test_failed_notification_is_retried_in_order)
{
    // The ATT pool is empty for the first two attempts.
    fake_bt.failures_left = 2;
    auto tick = bytes_from<STATUS_PACKET + SONAR_PACKET>(1);
    write(tick);
    zassert_true(stream.flush());

    run_work();
    zassert_equal(fake_bt.send_attempts, 1);
    zassert_true(fake_bt.sent.empty());

    // Retried every 10 ms, without losing or reordering bytes.
    run_retries();
    zassert_equal(fake_bt.send_attempts, 4);
    assert_sent(tick.data(), tick.size());
}

ZTEST(nus_stream, test_full_backlog_drops_whole_flushes)
{
    // The link is stalled: the backlog holds two full notifications.
    fake_bt.fail_all = true;
    auto first = bytes_from<MAX_PAYLOAD>(0);
    auto second = bytes_from<MAX_PAYLOAD>(100);
    write(first);
    zassert_true(stream.flush());
    write(second);
    zassert_true(stream.flush());

    // A third flush doesn't fit, and is dropped whole rather than cutting
    // a packet in half.
    write(bytes_from<SONAR_PACKET>(200));
    zassert_false(stream.flush());

    // Once the link recovers, exactly the first two arrive...
    fake_bt.fail_all = false;
    run_retries();
    etl::array<uint8_t, 2 * MAX_PAYLOAD> expected;
    for (size_t i = 0; i < MAX_PAYLOAD; i++) {
        expected[i] = first[i];
        expected[MAX_PAYLOAD + i] = second[i];
    }
    assert_sent(expected.data(), expected.size());

    // ...and new flushes are accepted again.
    auto later = bytes_from<SONAR_PACKET>(50);
    write(later);
    zassert_true(stream.flush());
    run_work();
    zassert_equal(fake_bt.sent.size(), 2 * MAX_PAYLOAD + SONAR_PACKET);
}

ZTEST(nus_stream, test_unsubscribing_discards_unsent_data)
{
    fake_bt.fail_all = true;
    write(bytes_from<STATUS_PACKET + SONAR_PACKET>(1));
    zassert_true(stream.flush());
    run_work();

    // Left in the backlog, with a retry pending, when the phone
    // unsubscribes. The backlog is discarded at once, not at the retry: a
    // phone resubscribing before then must not receive it.
    fake_bt.subscribe(false);
    run_work();
    fake_bt.fail_all = false;
    fake_bt.subscribe(true);
    run_retries();
    zassert_true(fake_bt.sent.empty());
}

ZTEST(nus_stream, test_write_rejects_data_longer_than_a_notification)
{
    zassert_equal(write(bytes_from<MAX_PAYLOAD + 1>(0)), 0);
    zassert_equal(write(bytes_from<MAX_PAYLOAD>(0)), MAX_PAYLOAD);
}

ZTEST(nus_stream, test_write_flushes_first_when_data_would_not_fit)
{
    auto first = bytes_from<200>(0);
    auto second = bytes_from<100>(200);
    zassert_equal(write(first), 200);
    zassert_equal(write(second), 100);

    // The first 200 bytes went out on their own...
    run_work();
    assert_sent(first.data(), first.size());

    // ...and the rest follows with the next flush.
    zassert_true(stream.flush());
    run_work();
    zassert_equal(fake_bt.sent.size(), 300);
    zassert_mem_equal(fake_bt.sent.data() + 200, second.data(), second.size());
}

ZTEST(nus_stream, test_single_byte_write)
{
    zassert_equal(stream.write(static_cast<uint8_t>(0x42)), 1);
    zassert_true(stream.flush());
    run_work();
    const uint8_t expected[] = { 0x42 };
    assert_sent(expected, 1);
}

ZTEST_SUITE(nus_stream, nullptr, setup, before_each, nullptr, nullptr);
