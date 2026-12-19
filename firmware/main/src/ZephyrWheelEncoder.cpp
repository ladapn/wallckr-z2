#include "ZephyrWheelEncoder.h"

#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(wallckr);

int ZephyrWheelEncoder::read_raw(int32_t& count)
{
    if (int ret = sensor_sample_fetch(qdec)) {
        return ret;
    }
    sensor_value value { };
    if (int ret = sensor_channel_get(qdec, SENSOR_CHAN_ENCODER_COUNT, &value)) {
        return ret;
    }
    count = value.val1;
    return 0;
}

int ZephyrWheelEncoder::init()
{
    if (!device_is_ready(qdec)) {
        return -ENODEV;
    }
    return read_raw(last_count);
}

bool ZephyrWheelEncoder::read_counts(int32_t& counts)
{
    int32_t count = 0;
    if (int ret = read_raw(count)) {
        // The motor stops on every failed read, so log when reading starts to
        // fail rather than on each one.
        if (!failing) {
            LOG_WRN("Encoder read failed: %d", ret);
            failing = true;
        }
        return false;
    }
    failing = false;

    int32_t delta = count - last_count;
    if (delta >= counter_modulus / 2) {
        delta -= counter_modulus;
    } else if (delta < -counter_modulus / 2) {
        delta += counter_modulus;
    }
    last_count = count;
    counts = reversed ? -delta : delta;
    return true;
}
