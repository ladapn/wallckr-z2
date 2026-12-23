#ifndef ZEPHYR_ANALOG_SENSORS_H
#define ZEPHYR_ANALOG_SENSORS_H

#include "IBatterySensor.h"
#include "ICurrentSensor.h"

#include <zephyr/drivers/adc.h>

/**
 * IBatterySensor on an ADC channel behind the battery voltage divider.
 * Reports the battery pack voltage, not the voltage at the ADC pin.
 *
 * A failed read reports the last good reading instead: Battery takes a low
 * reading as a dead pack, and a cutoff stops the robot until reset, so one
 * transient ADC error must not read as 0 mV. After MAX_FAILED_READS failures
 * in a row it reports 0 after all, so a broken ADC still trips the cutoff
 * rather than running the pack flat on a stale reading.
 */
class ZephyrBatterySensor : public IBatterySensor {
    // 5 s at one status check per second.
    static constexpr unsigned int MAX_FAILED_READS = 5;

    adc_dt_spec channel;
    uint32_t full_ohms;
    uint32_t output_ohms;
    // Last good reading, or 0 before the first one.
    uint16_t last_raw = 0;
    uint16_t last_battery_mv = 0;
    unsigned int failed_reads = 0;

    // Read the channel, updating last_raw and last_battery_mv on success, and
    // zeroing them after MAX_FAILED_READS failures in a row.
    void update();

public:
    /**
     * @param[in] channel ADC channel on the divider output
     * @param[in] full_ohms resistance of the whole divider
     * @param[in] output_ohms resistance the ADC pin is measured across
     */
    ZephyrBatterySensor(const adc_dt_spec& channel, uint32_t full_ohms, uint32_t output_ohms)
        : channel(channel)
        , full_ohms(full_ohms)
        , output_ohms(output_ohms)
    {
    }

    /**
     * Set up the ADC channel.
     * @return 0 on success, a negative errno otherwise
     */
    int init();

    /**
     * @return raw 12-bit ADC value; the last good one if the read fails, 0
     * if none succeeded yet or after MAX_FAILED_READS failures in a row
     */
    uint16_t get_battery_voltage_adc() override;

    /**
     * @return battery pack voltage in mV; the last good value if the read
     * fails, 0 if none succeeded yet or after MAX_FAILED_READS failures in a
     * row (which Battery treats as a dead battery, so the robot doesn't run
     * without a valid reading)
     */
    uint16_t get_battery_voltage_mVDC() override;
};

/**
 * ICurrentSensor for the INA169 high-side monitor: its output current
 * through the load resistor gives a voltage proportional to the total robot
 * current.
 */
class ZephyrCurrentSensor : public ICurrentSensor {
    adc_dt_spec channel;
    uint32_t sense_resistor_milli_ohms;
    uint32_t gain_mult;
    uint32_t gain_div;

public:
    /**
     * @param[in] channel ADC channel on the INA169 output
     * @param[in] sense_resistor_milli_ohms sense resistor value
     * @param[in] gain_mult, gain_div voltage gain from the sense resistor to
     * the ADC pin, as a fraction (INA169 transconductance x load resistor)
     */
    ZephyrCurrentSensor(
        const adc_dt_spec& channel, uint32_t sense_resistor_milli_ohms, uint32_t gain_mult, uint32_t gain_div)
        : channel(channel)
        , sense_resistor_milli_ohms(sense_resistor_milli_ohms)
        , gain_mult(gain_mult)
        , gain_div(gain_div)
    {
    }

    /**
     * Set up the ADC channel.
     * @return 0 on success, a negative errno otherwise
     */
    int init();

    /**
     * @return total robot current in mA, or 0 if the read fails
     */
    uint16_t get_current_mA() override;
};

#endif // ZEPHYR_ANALOG_SENSORS_H
