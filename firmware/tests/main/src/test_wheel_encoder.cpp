#include "ZephyrWheelEncoder.h"

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/ztest.h>

namespace {

// A stand-in for the STM32 qdec, which native_sim doesn't have: a sensor
// device whose encoder count the tests set, or whose fetch fails.
int32_t fake_count;
bool fake_fetch_fails;
bool fake_get_fails;

int fake_sample_fetch(const device*, sensor_channel)
{
    return fake_fetch_fails ? -EIO : 0;
}

int fake_channel_get(const device*, sensor_channel channel, sensor_value* value)
{
    if (fake_get_fails || channel != SENSOR_CHAN_ENCODER_COUNT) {
        return -ENOTSUP;
    }
    value->val1 = fake_count;
    value->val2 = 0;
    return 0;
}

// In the sensor API section, where the sensor calls check a device's API is.
DEVICE_API(sensor, fake_qdec_api) = {
    .sample_fetch = fake_sample_fetch,
    .channel_get = fake_channel_get,
};

} // namespace

DEVICE_DEFINE(fake_qdec, "fake_qdec", nullptr, nullptr, nullptr, nullptr, POST_KERNEL,
    CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &fake_qdec_api);

namespace {

// The board's modulus (65,360) works the same way; a small one keeps the wrap
// cases readable.
const int32_t MODULUS = 1000;
const device* const qdec = DEVICE_GET(fake_qdec);

void before_each(void*)
{
    fake_count = 0;
    fake_fetch_fails = false;
    fake_get_fails = false;
}

int32_t read(ZephyrWheelEncoder& encoder)
{
    int32_t counts = 12345;
    zassert_true(encoder.read_counts(counts));
    return counts;
}

} // namespace

ZTEST(wheel_encoder, test_counts_since_the_previous_read)
{
    fake_count = 100;
    ZephyrWheelEncoder encoder(qdec, MODULUS, false);
    zassert_ok(encoder.init());

    fake_count = 130;
    zassert_equal(read(encoder), 30, "counted from the reading taken by init()");
    fake_count = 120;
    zassert_equal(read(encoder), -10);
    zassert_equal(read(encoder), 0);
}

ZTEST(wheel_encoder, test_wraps_the_shorter_way_round)
{
    fake_count = 990;
    ZephyrWheelEncoder encoder(qdec, MODULUS, false);
    zassert_ok(encoder.init());

    fake_count = 15; // 990 -> 999 -> 0 -> 15
    zassert_equal(read(encoder), 25);
    fake_count = 980; // 15 -> 0 -> 999 -> 980
    zassert_equal(read(encoder), -35);
}

ZTEST(wheel_encoder, test_half_the_range_is_the_limit)
{
    ZephyrWheelEncoder encoder(qdec, MODULUS, false);
    zassert_ok(encoder.init());

    fake_count = MODULUS / 2 - 1;
    zassert_equal(read(encoder), MODULUS / 2 - 1);
    fake_count = 0;
    zassert_equal(read(encoder), -(MODULUS / 2 - 1));
    // Exactly half way round reads as backwards: [-modulus / 2, modulus / 2).
    fake_count = MODULUS / 2;
    zassert_equal(read(encoder), -MODULUS / 2);
}

ZTEST(wheel_encoder, test_reversed_negates)
{
    ZephyrWheelEncoder encoder(qdec, MODULUS, true);
    zassert_ok(encoder.init());

    fake_count = 40;
    zassert_equal(read(encoder), -40);
    fake_count = MODULUS - 10; // 40 -> 0 -> 990: 50 counts down
    zassert_equal(read(encoder), 50);
}

ZTEST(wheel_encoder, test_failed_read_keeps_the_reference)
{
    ZephyrWheelEncoder encoder(qdec, MODULUS, false);
    zassert_ok(encoder.init());

    fake_count = 20;
    fake_fetch_fails = true;
    int32_t counts = 12345;
    zassert_false(encoder.read_counts(counts));
    zassert_equal(counts, 12345, "left unchanged");

    // The next good read covers the time since the last good one.
    fake_fetch_fails = false;
    fake_count = 50;
    zassert_equal(read(encoder), 50);
}

ZTEST(wheel_encoder, test_failed_channel_get_keeps_the_reference)
{
    ZephyrWheelEncoder encoder(qdec, MODULUS, false);
    zassert_ok(encoder.init());

    fake_count = 20;
    fake_get_fails = true;
    int32_t counts = 12345;
    zassert_false(encoder.read_counts(counts));
    zassert_equal(counts, 12345, "left unchanged");

    fake_get_fails = false;
    fake_count = 50;
    zassert_equal(read(encoder), 50);
}

ZTEST(wheel_encoder, test_init_fails_when_the_first_read_does)
{
    fake_fetch_fails = true;
    ZephyrWheelEncoder encoder(qdec, MODULUS, false);

    zassert_equal(encoder.init(), -EIO);
}

ZTEST_SUITE(wheel_encoder, NULL, NULL, before_each, NULL, NULL);
