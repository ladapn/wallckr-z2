#include "ZephyrAnalogSensors.h"

#include <zephyr/drivers/adc/adc_emul.h>
#include <zephyr/ztest.h>

namespace {

const adc_dt_spec battery_channel = ADC_DT_SPEC_GET(DT_NODELABEL(battery_voltage));
const adc_dt_spec current_channel = ADC_DT_SPEC_GET(DT_NODELABEL(supply_current));

#define BATTERY_NODE DT_NODELABEL(battery_voltage)
#define CURRENT_NODE DT_NODELABEL(supply_current)

ZephyrBatterySensor make_battery_sensor()
{
    return ZephyrBatterySensor(
        battery_channel, DT_PROP(BATTERY_NODE, full_ohms), DT_PROP(BATTERY_NODE, output_ohms));
}

ZephyrCurrentSensor make_current_sensor()
{
    return ZephyrCurrentSensor(current_channel, DT_PROP(CURRENT_NODE, sense_resistor_milli_ohms),
        DT_PROP(CURRENT_NODE, sense_gain_mult), DT_PROP(CURRENT_NODE, sense_gain_div));
}

// The emulator returns raw values as given; the adapter converts them with
// the 3.3 V reference at 12 bit: pin mV = raw * 3300 / 4096. The battery
// adapter then multiplies by 5 for the divider.
void set_raw(const adc_dt_spec& channel, uint32_t raw)
{
    zassert_ok(adc_emul_const_raw_value_set(channel.dev, channel.channel_id, raw));
}

int fail_read(const device*, unsigned int, void*, uint32_t*)
{
    return -EIO;
}

void make_reads_fail(const adc_dt_spec& channel)
{
    zassert_ok(adc_emul_raw_value_func_set(channel.dev, channel.channel_id, fail_read, nullptr));
}

void before_each(void*)
{
    set_raw(battery_channel, 0);
    set_raw(current_channel, 0);
}

} // namespace

ZTEST(analog_sensors, test_battery_reports_raw_value_and_pack_millivolts)
{
    ZephyrBatterySensor sensor = make_battery_sensor();
    zassert_ok(sensor.init());

    set_raw(battery_channel, 2048);
    zassert_equal(sensor.get_battery_voltage_adc(), 2048);
    zassert_equal(sensor.get_battery_voltage_mVDC(), 8250);

    set_raw(battery_channel, 1000);
    zassert_equal(sensor.get_battery_voltage_adc(), 1000);
    zassert_equal(sensor.get_battery_voltage_mVDC(), 4025);

    set_raw(battery_channel, 4095);
    zassert_equal(sensor.get_battery_voltage_mVDC(), 16495);
}

ZTEST(analog_sensors, test_battery_keeps_last_reading_through_a_few_failed_reads)
{
    ZephyrBatterySensor sensor = make_battery_sensor();
    zassert_ok(sensor.init());

    set_raw(battery_channel, 2048);
    zassert_equal(sensor.get_battery_voltage_mVDC(), 8250);

    // Four failures in a row still report the last good reading, raw value
    // included (each call is a read).
    make_reads_fail(battery_channel);
    for (int i = 0; i < 3; i++) {
        zassert_equal(sensor.get_battery_voltage_mVDC(), 8250, "failure %d", i + 1);
    }
    zassert_equal(sensor.get_battery_voltage_adc(), 2048);

    // A good read resets the count.
    set_raw(battery_channel, 1000);
    zassert_equal(sensor.get_battery_voltage_mVDC(), 4025);
    make_reads_fail(battery_channel);
    for (int i = 0; i < 4; i++) {
        zassert_equal(sensor.get_battery_voltage_mVDC(), 4025, "failure %d after recovery", i + 1);
    }
}

ZTEST(analog_sensors, test_battery_reports_zero_after_five_failed_reads)
{
    ZephyrBatterySensor sensor = make_battery_sensor();
    zassert_ok(sensor.init());

    set_raw(battery_channel, 2048);
    zassert_equal(sensor.get_battery_voltage_mVDC(), 8250);

    // The fifth failure in a row reads as a dead battery, so a broken ADC
    // trips the cutoff; so does every one after it.
    make_reads_fail(battery_channel);
    for (int i = 0; i < 4; i++) {
        zassert_equal(sensor.get_battery_voltage_mVDC(), 8250, "failure %d", i + 1);
    }
    zassert_equal(sensor.get_battery_voltage_mVDC(), 0);
    zassert_equal(sensor.get_battery_voltage_mVDC(), 0);
    zassert_equal(sensor.get_battery_voltage_adc(), 0);

    // It recovers with the next good read.
    set_raw(battery_channel, 2048);
    zassert_equal(sensor.get_battery_voltage_mVDC(), 8250);
    zassert_equal(sensor.get_battery_voltage_adc(), 2048);
}

ZTEST(analog_sensors, test_battery_reports_zero_if_no_read_succeeded)
{
    ZephyrBatterySensor sensor = make_battery_sensor();
    zassert_ok(sensor.init());

    make_reads_fail(battery_channel);
    zassert_equal(sensor.get_battery_voltage_mVDC(), 0);
    zassert_equal(sensor.get_battery_voltage_adc(), 0);
}

ZTEST(analog_sensors, test_current_is_pin_millivolts_over_1_65)
{
    ZephyrCurrentSensor sensor = make_current_sensor();
    zassert_ok(sensor.init());

    zassert_equal(sensor.get_current_mA(), 0);

    // 1650 mV at the pin = 1 A.
    set_raw(current_channel, 2048);
    zassert_equal(sensor.get_current_mA(), 1000);

    // 805 mV: 805 / 1.65 = 487.9, truncated.
    set_raw(current_channel, 1000);
    zassert_equal(sensor.get_current_mA(), 487);

    // Full scale, 3299 mV.
    set_raw(current_channel, 4095);
    zassert_equal(sensor.get_current_mA(), 1999);
}

ZTEST(analog_sensors, test_current_reports_zero_on_failed_read)
{
    ZephyrCurrentSensor sensor = make_current_sensor();
    zassert_ok(sensor.init());

    set_raw(current_channel, 2048);
    zassert_equal(sensor.get_current_mA(), 1000);

    // Unlike the battery, a failed read isn't held over.
    make_reads_fail(current_channel);
    zassert_equal(sensor.get_current_mA(), 0);

    set_raw(current_channel, 2048);
    zassert_equal(sensor.get_current_mA(), 1000);
}

ZTEST(analog_sensors, test_channels_read_independently)
{
    ZephyrBatterySensor battery = make_battery_sensor();
    ZephyrCurrentSensor current = make_current_sensor();
    zassert_ok(battery.init());
    zassert_ok(current.init());

    set_raw(battery_channel, 2048);
    set_raw(current_channel, 1000);
    zassert_equal(battery.get_battery_voltage_mVDC(), 8250);
    zassert_equal(current.get_current_mA(), 487);
}

ZTEST_SUITE(analog_sensors, nullptr, nullptr, before_each, nullptr, nullptr);
