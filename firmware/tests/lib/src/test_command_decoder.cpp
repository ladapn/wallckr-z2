#include "ExternalCommandDecoder.h"
#include "MotionConstants.h"
#include "OvladackaParser.h"
#include "RobotCommand.h"
#include "simulated_uart.h"

#include <zephyr/ztest.h>

namespace {

// Compare fields individually rather than raw struct bytes: RobotCommand
// has padding between its int fields and the trailing bool, and that
// padding is uninitialized - a memcmp of two separately constructed
// instances can spuriously differ even when every field matches.
void assert_commands_equal(const RobotCommand& expected, const RobotCommand& actual)
{
    zassert_equal(actual.desired_speed, expected.desired_speed);
    zassert_equal(actual.desired_servo_angle, expected.desired_servo_angle);
    zassert_equal(actual.enable_automatic_operation, expected.enable_automatic_operation);
}

// Send one ovladacka command for button ('a' to 'h') `presses` times, each in
// its own NUS write; return how many calls reported a command.
int press(char button, int presses, RobotCommand& command)
{
    const char in_data[] = { ':', button, '!', '\0' };
    OvladackaParser parser;
    int reported = 0;

    for (int i = 0; i < presses; i++) {
        SimulatedUART uart(in_data);
        InputStreamParser* parsers[] = { &parser };
        ExternalCommandDecoder decoder(uart, parsers);
        if (decoder.check_external_command(command)) {
            reported++;
        }
    }

    return reported;
}

} // namespace

ZTEST(command_decoder, test_simulated_uart)
{
    char in_data[] = "abcdEFGH";
    auto num_of_elements = sizeof(in_data) / sizeof(char);
    SimulatedUART sim_uart(in_data, num_of_elements);

    char out_data[num_of_elements];
    for (unsigned long i = 0; i < num_of_elements; i++) {
        out_data[i] = sim_uart.read();
    }

    zassert_mem_equal(out_data, in_data, num_of_elements);
}

ZTEST(command_decoder, test_check_external_command_speed_ovladacka)
{
    OvladackaParser in_parser;
    char in_data[] = ":a!";
    SimulatedUART sim_uart(in_data, sizeof(in_data) / sizeof(char));
    InputStreamParser* parsers[] = { &in_parser };
    ExternalCommandDecoder ext_comm_dec(sim_uart, parsers);

    RobotCommand rob_cmd_actual;
    RobotCommand rob_cmd_expected;

    rob_cmd_expected.desired_speed = SPEED_INCREMENT;

    ext_comm_dec.check_external_command(rob_cmd_actual);

    assert_commands_equal(rob_cmd_expected, rob_cmd_actual);
}

ZTEST(command_decoder, test_check_external_command_angle_ovladacka)
{
    OvladackaParser in_parser;
    char in_data[] = ":b!";
    SimulatedUART sim_uart(in_data, sizeof(in_data) / sizeof(char));
    InputStreamParser* parsers[] = { &in_parser };
    ExternalCommandDecoder ext_comm_dec(sim_uart, parsers);

    RobotCommand rob_cmd_actual;
    RobotCommand rob_cmd_expected;

    rob_cmd_expected.desired_servo_angle = SERVO_CENTER - SERVO_INCREMENT;

    ext_comm_dec.check_external_command(rob_cmd_actual);

    assert_commands_equal(rob_cmd_expected, rob_cmd_actual);
}

// Several commands read in one go (as happens when NUS writes pile up while
// the control thread pings the sensors) each take effect.
ZTEST(command_decoder, test_check_external_command_burst_ovladacka)
{
    OvladackaParser in_parser;
    char in_data[] = ":a!:a!:b!";
    // Without the trailing '\0', which is not part of the stream.
    SimulatedUART sim_uart(in_data, sizeof(in_data) - 1);
    InputStreamParser* parsers[] = { &in_parser };
    ExternalCommandDecoder ext_comm_dec(sim_uart, parsers);

    RobotCommand rob_cmd_actual;
    RobotCommand rob_cmd_expected;

    rob_cmd_expected.desired_speed = 2 * SPEED_INCREMENT;
    rob_cmd_expected.desired_servo_angle = SERVO_CENTER - SERVO_INCREMENT;

    // Drain the stream the way the control thread does.
    int calls = 0;
    while (sim_uart.available() > 0) {
        ext_comm_dec.check_external_command(rob_cmd_actual);
        zassert_true(++calls <= 3, "one call per command at most");
    }

    assert_commands_equal(rob_cmd_expected, rob_cmd_actual);
}

ZTEST(command_decoder, test_no_command_leaves_command_unchanged)
{
    OvladackaParser parser;
    SimulatedUART uart("xyz");
    InputStreamParser* parsers[] = { &parser };
    ExternalCommandDecoder decoder(uart, parsers);

    RobotCommand actual;
    RobotCommand expected;

    zassert_false(decoder.check_external_command(actual));
    // Nothing left to read.
    zassert_false(decoder.check_external_command(actual));

    assert_commands_equal(expected, actual);
}

ZTEST(command_decoder, test_speed_down)
{
    RobotCommand actual;
    RobotCommand expected;
    expected.desired_speed = -SPEED_INCREMENT;

    zassert_equal(press('c', 1, actual), 1);

    assert_commands_equal(expected, actual);
}

// A press that would go past MAX_SPEED is still reported, but changes nothing.
ZTEST(command_decoder, test_speed_up_stops_at_max_speed)
{
    constexpr int STEPS_TO_MAX = MAX_SPEED / SPEED_INCREMENT;
    RobotCommand actual;
    RobotCommand expected;
    expected.desired_speed = STEPS_TO_MAX * SPEED_INCREMENT;

    zassert_equal(press('a', STEPS_TO_MAX + 1, actual), STEPS_TO_MAX + 1);

    assert_commands_equal(expected, actual);
}

ZTEST(command_decoder, test_speed_down_stops_at_max_reverse_speed)
{
    constexpr int STEPS_TO_MAX = MAX_SPEED / SPEED_INCREMENT;
    RobotCommand actual;
    RobotCommand expected;
    expected.desired_speed = -STEPS_TO_MAX * SPEED_INCREMENT;

    zassert_equal(press('c', STEPS_TO_MAX + 1, actual), STEPS_TO_MAX + 1);

    assert_commands_equal(expected, actual);
}

ZTEST(command_decoder, test_angle_left)
{
    RobotCommand actual;
    RobotCommand expected;
    expected.desired_servo_angle = SERVO_CENTER + SERVO_INCREMENT;

    zassert_equal(press('d', 1, actual), 1);

    assert_commands_equal(expected, actual);
}

ZTEST(command_decoder, test_angle_left_stops_at_max_left)
{
    constexpr int STEPS_TO_MAX = (SERVO_MAX_LEFT - SERVO_CENTER) / SERVO_INCREMENT;
    RobotCommand actual;
    RobotCommand expected;
    expected.desired_servo_angle = SERVO_CENTER + STEPS_TO_MAX * SERVO_INCREMENT;

    zassert_equal(press('d', STEPS_TO_MAX + 1, actual), STEPS_TO_MAX + 1);

    assert_commands_equal(expected, actual);
}

ZTEST(command_decoder, test_angle_right_stops_at_min_right)
{
    constexpr int STEPS_TO_MIN = (SERVO_CENTER - SERVO_MIN_RIGHT) / SERVO_INCREMENT;
    RobotCommand actual;
    RobotCommand expected;
    expected.desired_servo_angle = SERVO_CENTER - STEPS_TO_MIN * SERVO_INCREMENT;

    zassert_equal(press('b', STEPS_TO_MIN + 1, actual), STEPS_TO_MIN + 1);

    assert_commands_equal(expected, actual);
}

// Triangle centers the steering and leaves the speed alone.
ZTEST(command_decoder, test_triangle_centers_steering)
{
    RobotCommand actual;
    RobotCommand expected;
    expected.desired_speed = SPEED_INCREMENT;

    press('a', 1, actual);
    press('d', 2, actual);
    zassert_equal(press('e', 1, actual), 1);

    assert_commands_equal(expected, actual);
}

// Circle switches between automatic and manual operation.
ZTEST(command_decoder, test_circle_toggles_automatic_operation)
{
    RobotCommand actual;

    zassert_equal(press('f', 1, actual), 1);
    zassert_false(actual.enable_automatic_operation);

    zassert_equal(press('f', 1, actual), 1);
    zassert_true(actual.enable_automatic_operation);
}

// X and square stop the motor and leave the steering alone.
ZTEST(command_decoder, test_x_and_square_stop_the_motor)
{
    const char buttons[] = { 'g', 'h' };
    for (char button : buttons) {
        RobotCommand actual;
        RobotCommand expected;
        expected.desired_servo_angle = SERVO_CENTER + SERVO_INCREMENT;

        press('a', 2, actual);
        press('d', 1, actual);
        zassert_equal(press(button, 1, actual), 1);

        assert_commands_equal(expected, actual);
    }
}

ZTEST_SUITE(command_decoder, NULL, NULL, NULL, NULL, NULL);
