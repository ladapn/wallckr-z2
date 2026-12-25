#ifndef ZEPHYR_WHEEL_ENCODER_H
#define ZEPHYR_WHEEL_ENCODER_H

#include "IWheelEncoder.h"

#include <zephyr/device.h>

/**
 * IWheelEncoder on a quadrature decoder sensor device (the STM32 qdec on
 * TIM4), read through SENSOR_CHAN_ENCODER_COUNT. The counter wraps, so each
 * reading is taken modulo its range, the shorter way round.
 */
class ZephyrWheelEncoder : public IWheelEncoder {
    const device* qdec;
    int32_t counter_modulus;
    bool reversed;
    int32_t last_count = 0;
    bool failing = false;

    int read_raw(int32_t& count);

public:
    /**
     * @param[in] qdec quadrature decoder sensor device
     * @param[in] counter_modulus number of distinct counter values: the
     * counter runs from 0 to counter_modulus - 1, then wraps
     * @param[in] reversed true if the counter counts down when driving forward
     * (see "Drivetrain" in docs/DESIGN_NOTES.md)
     */
    ZephyrWheelEncoder(const device* qdec, int32_t counter_modulus, bool reversed)
        : qdec(qdec)
        , counter_modulus(counter_modulus)
        , reversed(reversed)
    {
    }

    /**
     * Check the device and take the first reading, which later readings are
     * counted from.
     * @return 0 on success, a negative errno otherwise
     */
    int init();

    bool read_counts(int32_t& counts) override;
};

#endif // ZEPHYR_WHEEL_ENCODER_H
