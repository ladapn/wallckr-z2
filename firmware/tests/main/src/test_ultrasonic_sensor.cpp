#include "ZephyrUltrasonicSensor.h"

#include <etl/array.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/ztest.h>

namespace {

// main.cpp's maximum distance.
constexpr unsigned int MAX_DISTANCE_CM = 200;
// The adapter's timeouts: the echo must start within 5.8 ms of the trigger,
// and must be shorter than (200 + 1) * 57 us. (NewPing waits longer for the
// echo to start; the shorter wait keeps a reading within ~17 ms.)
constexpr uint32_t MAX_SENSOR_DELAY_US = 5800;
constexpr uint32_t MAX_ECHO_US = 11457;
// When an HY-SRF05 typically starts its echo pulse after the trigger.
constexpr uint32_t ECHO_DELAY_US = 450;
// How long an HY-SRF05 holds its echo high when nothing reflects.
constexpr uint32_t OUT_OF_RANGE_ECHO_US = 30000;

const gpio_dt_spec trigger = GPIO_DT_SPEC_GET(DT_NODELABEL(ultrasonic), trigger_gpios);
const gpio_dt_spec echo = GPIO_DT_SPEC_GET(DT_NODELABEL(ultrasonic), echo_gpios);

// One sensor for the whole suite: the adapter has no way to remove its echo
// callback from the GPIO port, so it must outlive every test.
ZephyrUltrasonicSensor sonar(trigger, echo, MAX_DISTANCE_CM);

// Echo pulse width for a distance, in the middle of its 57 us step.
constexpr uint32_t width_for_cm(uint32_t cm)
{
    return cm * 57 + 28;
}

/**
 * Fake HY-SRF05 on the emulated GPIO: on each trigger pulse it plays back
 * scripted echo edges, timed from the trigger's falling edge. It sees the
 * pulse by reading the trigger pin back, which the emulator allows when a
 * pin is both output and input.
 */
struct FakeSonar {
    struct Edge {
        uint32_t at_us;
        int value;
    };

    gpio_callback trigger_callback;
    k_timer timer;
    etl::array<Edge, 4> edges;
    size_t edge_count;
    size_t next_edge;
    uint32_t trigger_rise_cycles;
    uint32_t trigger_pulse_us;
    unsigned int trigger_pulses;
} fake;

void on_trigger_edge(const device*, gpio_callback*, gpio_port_pins_t)
{
    uint32_t now = k_cycle_get_32();
    if (gpio_pin_get_dt(&trigger) > 0) {
        fake.trigger_rise_cycles = now;
        return;
    }

    fake.trigger_pulse_us = k_cyc_to_us_floor32(now - fake.trigger_rise_cycles);
    fake.trigger_pulses++;
    fake.next_edge = 0;
    if (fake.edge_count > 0) {
        k_timer_start(&fake.timer, K_USEC(fake.edges[0].at_us), K_NO_WAIT);
    }
}

void on_edge_due(k_timer*)
{
    const auto& edge = fake.edges[fake.next_edge];
    gpio_emul_input_set(echo.port, echo.pin, edge.value);

    fake.next_edge++;
    if (fake.next_edge < fake.edge_count) {
        k_timer_start(&fake.timer, K_USEC(fake.edges[fake.next_edge].at_us - edge.at_us), K_NO_WAIT);
    }
}

void script(const FakeSonar::Edge* edges, size_t count)
{
    zassert_true(count <= fake.edges.size());
    for (size_t i = 0; i < count; i++) {
        fake.edges[i] = edges[i];
    }
    fake.edge_count = count;
}

// The sensor answers the next trigger with one echo pulse.
void echo_pulse(uint32_t delay_us, uint32_t width_us)
{
    const FakeSonar::Edge edges[] = { { delay_us, 1 }, { delay_us + width_us, 0 } };
    script(edges, 2);
}

struct Ping {
    unsigned long cm;
    uint32_t elapsed_us;
};

Ping ping()
{
    uint32_t start = k_cycle_get_32();
    unsigned long cm = sonar.get_distance_raw_cm();
    return { cm, k_cyc_to_us_floor32(k_cycle_get_32() - start) };
}

// Let edges still scripted after a measurement gave up arrive, while the
// adapter isn't measuring.
void wait_for_late_edges()
{
    k_msleep(40);
    zassert_equal(fake.next_edge, fake.edge_count, "late edges didn't arrive");
}

void* setup()
{
    zassert_ok(sonar.init());

    // init() leaves the trigger an output, low.
    gpio_flags_t flags = 0;
    zassert_ok(gpio_emul_flags_get(trigger.port, trigger.pin, &flags));
    zassert_true(flags & GPIO_OUTPUT);
    zassert_equal(gpio_emul_output_get(trigger.port, trigger.pin), 0);

    // Read the trigger back so the fake sees its pulses.
    zassert_ok(gpio_pin_configure_dt(&trigger, GPIO_OUTPUT_INACTIVE | GPIO_INPUT));
    zassert_ok(gpio_pin_interrupt_configure_dt(&trigger, GPIO_INT_EDGE_BOTH));
    gpio_init_callback(&fake.trigger_callback, on_trigger_edge, BIT(trigger.pin));
    zassert_ok(gpio_add_callback_dt(&trigger, &fake.trigger_callback));
    k_timer_init(&fake.timer, on_edge_due, nullptr);
    return nullptr;
}

void before_each(void*)
{
    k_timer_stop(&fake.timer);
    fake.edge_count = 0;
    fake.next_edge = 0;
    fake.trigger_pulses = 0;
    fake.trigger_pulse_us = 0;
    gpio_emul_input_set(echo.port, echo.pin, 0);
}

} // namespace

ZTEST(ultrasonic_sensor, test_sends_one_trigger_pulse_per_reading)
{
    echo_pulse(ECHO_DELAY_US, width_for_cm(20));
    ping();

    zassert_equal(fake.trigger_pulses, 1);
    zassert_true(fake.trigger_pulse_us >= 10, "pulse %u us", fake.trigger_pulse_us);
    zassert_equal(gpio_pin_get_dt(&trigger), 0);
}

ZTEST(ultrasonic_sensor, test_converts_echo_width_to_cm)
{
    const uint32_t distances[] = { 2, 20, 57, 100, 199, 200 };
    for (auto cm : distances) {
        echo_pulse(ECHO_DELAY_US, width_for_cm(cm));
        zassert_equal(ping().cm, cm);
    }

    // 57 us per cm, truncated, as NewPing's default: 19.6 and 21.0 cm.
    // (Away from the step edges, so a tick more or less doesn't matter.)
    echo_pulse(ECHO_DELAY_US, 1120);
    zassert_equal(ping().cm, 19);
    echo_pulse(ECHO_DELAY_US, 1196);
    zassert_equal(ping().cm, 20);
}

ZTEST(ultrasonic_sensor, test_reports_max_distance_without_echo)
{
    // Nothing scripted: the echo never starts, and the wait for it to start
    // gives up after 5.8 ms.
    Ping result = ping();

    zassert_equal(result.cm, MAX_DISTANCE_CM);
    zassert_between_inclusive(result.elapsed_us, MAX_SENSOR_DELAY_US, MAX_SENSOR_DELAY_US + 100);
}

ZTEST(ultrasonic_sensor, test_waits_up_to_5_8_ms_for_the_echo_to_start)
{
    echo_pulse(MAX_SENSOR_DELAY_US - 100, width_for_cm(20));
    zassert_equal(ping().cm, 20);

    // Starting later counts as no echo; its edges then arrive unheeded.
    echo_pulse(MAX_SENSOR_DELAY_US + 100, width_for_cm(20));
    Ping late = ping();
    zassert_equal(late.cm, MAX_DISTANCE_CM);
    zassert_true(late.elapsed_us < MAX_SENSOR_DELAY_US + 100, "took %u us", late.elapsed_us);
    wait_for_late_edges();

    echo_pulse(ECHO_DELAY_US, width_for_cm(30));
    zassert_equal(ping().cm, 30);
}

ZTEST(ultrasonic_sensor, test_never_reads_more_than_max_distance)
{
    // 200.7 cm: just inside the limit, truncated to the maximum.
    echo_pulse(ECHO_DELAY_US, MAX_ECHO_US - 17);
    zassert_equal(ping().cm, MAX_DISTANCE_CM);

    // Exactly at the limit (201 cm): the echo ends just before the wait for
    // it times out, so the width check must reject it.
    echo_pulse(ECHO_DELAY_US, MAX_ECHO_US);
    zassert_equal(ping().cm, MAX_DISTANCE_CM);

    // 201.2 cm: past the limit, so the wait times out, which also reads as
    // the maximum. (On the board, with 100 us ticks, such an echo can end
    // before the timeout and reach the width check instead.)
    echo_pulse(ECHO_DELAY_US, MAX_ECHO_US + 13);
    zassert_equal(ping().cm, MAX_DISTANCE_CM);
    wait_for_late_edges();
}

ZTEST(ultrasonic_sensor, test_gives_up_on_an_out_of_range_echo_at_max_distance)
{
    // The HY-SRF05 holds its echo high for ~30 ms when nothing reflects; the
    // reading stops waiting at 200 cm instead (~12 ms in all), so three
    // sensors fit in a 100 ms control step.
    echo_pulse(ECHO_DELAY_US, OUT_OF_RANGE_ECHO_US);
    Ping result = ping();

    zassert_equal(result.cm, MAX_DISTANCE_CM);
    zassert_between_inclusive(result.elapsed_us, ECHO_DELAY_US + MAX_ECHO_US, ECHO_DELAY_US + MAX_ECHO_US + 100);

    // The end of that echo arrives after the reading; it doesn't disturb the
    // next one.
    wait_for_late_edges();
    echo_pulse(ECHO_DELAY_US, width_for_cm(50));
    zassert_equal(ping().cm, 50);
}

ZTEST(ultrasonic_sensor, test_ignores_the_end_of_an_echo_already_under_way)
{
    // A stray falling edge before the echo starts must not end the
    // measurement. (Not a sequence a healthy HY-SRF05 produces: it ignores
    // triggers while its echo is high. NewPing would give up at once with the
    // pin high, reading 200 cm; this checks the adapter's guard against
    // stray edges, not v1's behavior.)
    gpio_emul_input_set(echo.port, echo.pin, 1);
    const FakeSonar::Edge edges[] = {
        { 100, 0 },
        { ECHO_DELAY_US, 1 },
        { ECHO_DELAY_US + width_for_cm(20), 0 },
    };
    script(edges, 3);

    zassert_equal(ping().cm, 20);
}

ZTEST(ultrasonic_sensor, test_filtered_distance_smooths_readings)
{
    // The only test reading the filtered distance, so the shared sensor's
    // filter starts fresh: the first reading passes through, then each
    // output is (3 * previous + reading) / 4.
    const uint32_t readings[] = { 100, 20, 20, 20 };
    const unsigned long expected[] = { 100, 80, 65, 53 };

    for (size_t i = 0; i < 4; i++) {
        echo_pulse(ECHO_DELAY_US, width_for_cm(readings[i]));
        zassert_equal(sonar.get_distance_filtered_cm(), expected[i], "reading %u", static_cast<unsigned int>(i));
    }
    // Each filtered reading is a measurement of its own.
    zassert_equal(fake.trigger_pulses, 4);
}

ZTEST_SUITE(ultrasonic_sensor, nullptr, setup, before_each, nullptr, nullptr);
