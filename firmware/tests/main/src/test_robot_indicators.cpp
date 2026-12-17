#include "ZephyrRobotIndicators.h"

#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/ztest.h>

namespace {

const gpio_dt_spec state1 = GPIO_DT_SPEC_GET(DT_NODELABEL(led_state1), gpios);
const gpio_dt_spec state2 = GPIO_DT_SPEC_GET(DT_NODELABEL(led_state2), gpios);
const gpio_dt_spec error = GPIO_DT_SPEC_GET(DT_NODELABEL(led_err), gpios);
const gpio_dt_spec* const all_leds[] = { &state1, &state2, &error };

// The pin level the emulator holds: the LEDs are active low, so 0 = lit.
int level(const gpio_dt_spec& led)
{
    return gpio_emul_output_get(led.port, led.pin);
}

bool lit(const gpio_dt_spec& led)
{
    return level(led) == 0;
}

ZephyrRobotIndicators make_indicators()
{
    return ZephyrRobotIndicators(state1, state2, error);
}

// Leave every pin driving its LED, so init() visibly turns them off.
void before_each(void*)
{
    for (const auto* led : all_leds) {
        zassert_ok(gpio_pin_configure_dt(led, GPIO_OUTPUT_ACTIVE));
    }
}

void assert_leds(bool expect_state1, bool expect_state2, bool expect_error)
{
    zassert_equal(lit(state1), expect_state1, "STATE1");
    zassert_equal(lit(state2), expect_state2, "STATE2");
    zassert_equal(lit(error), expect_error, "ERR");
}

} // namespace

ZTEST(robot_indicators, test_init_turns_all_leds_off)
{
    ZephyrRobotIndicators indicators = make_indicators();
    zassert_ok(indicators.init());

    // Off is the high level on these active-low pins, which before_each
    // left low.
    for (const auto* led : all_leds) {
        zassert_equal(level(*led), 1);
    }
}

ZTEST(robot_indicators, test_state_leds_show_robot_state)
{
    ZephyrRobotIndicators indicators = make_indicators();
    zassert_ok(indicators.init());

    // v1's meanings: STATE1 (v1's LED1) = wall following, STATE2 (LED2) =
    // avoiding.
    zassert_ok(indicators.indicate_robot_state(RobotIndicatorState::MOVING_FOLLOWING));
    assert_leds(true, false, false);

    zassert_ok(indicators.indicate_robot_state(RobotIndicatorState::MOVING_AVOIDING));
    assert_leds(false, true, false);

    // IDLE and ERROR turn off whichever state LED was lit.
    const RobotIndicatorState moving[] = { RobotIndicatorState::MOVING_FOLLOWING, RobotIndicatorState::MOVING_AVOIDING };
    const RobotIndicatorState stopped[] = { RobotIndicatorState::IDLE, RobotIndicatorState::ERROR };
    for (auto from : moving) {
        for (auto to : stopped) {
            zassert_ok(indicators.indicate_robot_state(from));
            zassert_ok(indicators.indicate_robot_state(to));
            assert_leds(false, false, false);
        }
    }
}

ZTEST(robot_indicators, test_battery_warning_toggles_err)
{
    ZephyrRobotIndicators indicators = make_indicators();
    zassert_ok(indicators.init());

    // Called on every status check while the battery is dead, so ERR
    // blinks at half the status check rate.
    zassert_ok(indicators.indicate_battery_warning());
    assert_leds(false, false, true);
    zassert_ok(indicators.indicate_battery_warning());
    assert_leds(false, false, false);
    zassert_ok(indicators.indicate_battery_warning());
    assert_leds(false, false, true);
}

ZTEST(robot_indicators, test_state_and_err_leds_are_independent)
{
    ZephyrRobotIndicators indicators = make_indicators();
    zassert_ok(indicators.init());

    zassert_ok(indicators.indicate_robot_state(RobotIndicatorState::MOVING_AVOIDING));
    zassert_ok(indicators.indicate_battery_warning());
    assert_leds(false, true, true);

    // A state change leaves ERR blinking where it was...
    zassert_ok(indicators.indicate_robot_state(RobotIndicatorState::IDLE));
    assert_leds(false, false, true);

    // ...and a warning leaves the state LEDs alone.
    zassert_ok(indicators.indicate_robot_state(RobotIndicatorState::MOVING_FOLLOWING));
    zassert_ok(indicators.indicate_battery_warning());
    assert_leds(true, false, false);
}

ZTEST(robot_indicators, test_init_failure_lights_err_steadily)
{
    ZephyrRobotIndicators indicators = make_indicators();
    zassert_ok(indicators.init());

    // Steady, unlike the battery warning: repeating it keeps ERR lit.
    zassert_ok(indicators.indicate_init_failure());
    assert_leds(false, false, true);
    zassert_ok(indicators.indicate_init_failure());
    assert_leds(false, false, true);
}

ZTEST_SUITE(robot_indicators, nullptr, nullptr, before_each, nullptr, nullptr);
