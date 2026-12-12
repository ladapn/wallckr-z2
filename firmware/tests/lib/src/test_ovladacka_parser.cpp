#include "OvladackaParser.h"
#include "simulated_uart.h"

#include <zephyr/ztest.h>

ZTEST(ovladacka_parser, test_decodes_every_button)
{
    struct {
        const char* input;
        JoystickCommand command;
    } const cases[] = {
        { ":a!", JoystickCommand::UP },
        { ":b!", JoystickCommand::RIGHT },
        { ":c!", JoystickCommand::DOWN },
        { ":d!", JoystickCommand::LEFT },
        { ":e!", JoystickCommand::UP_TRIANGLE },
        { ":f!", JoystickCommand::RIGHT_CIRCLE },
        { ":g!", JoystickCommand::DOWN_X },
        { ":h!", JoystickCommand::LEFT_SQUARE },
    };

    for (const auto& c : cases) {
        OvladackaParser parser;
        SimulatedUART uart(c.input);

        zassert_equal(parser.decode(uart), c.command, "input %s", c.input);
    }
}

ZTEST(ovladacka_parser, test_skips_bytes_before_start)
{
    OvladackaParser parser;
    // The stray "a!" differs from the command after ':', so decoding it
    // would show.
    SimulatedUART uart("xa!:b!");

    zassert_equal(parser.decode(uart), JoystickCommand::RIGHT);
    zassert_equal(uart.available(), 0);
}

// Only 'a' to 'h' are commands; anything else drops the packet.
ZTEST(ovladacka_parser, test_rejects_command_outside_a_to_h)
{
    const char* const inputs[] = { ":A!", ":i!", ":`!", ":!!" };

    for (const char* input : inputs) {
        OvladackaParser parser;
        SimulatedUART uart(input);

        zassert_equal(parser.decode(uart), JoystickCommand::NO_COMMAND, "input %s", input);
        zassert_equal(uart.available(), 0, "input %s", input);
    }
}

ZTEST(ovladacka_parser, test_recovers_after_rejected_command)
{
    OvladackaParser parser;
    SimulatedUART uart(":z!:b!");

    zassert_equal(parser.decode(uart), JoystickCommand::RIGHT);
}

ZTEST(ovladacka_parser, test_drops_command_without_ack)
{
    OvladackaParser parser;
    SimulatedUART uart(":a?:b!");

    zassert_equal(parser.decode(uart), JoystickCommand::RIGHT);
}

// A start character in the middle of a packet doesn't start a new one: it is
// taken as the bad command or ACK byte, and the command after it is lost.
// ovladacka always sends whole packets, so this is v1's behavior, kept.
ZTEST(ovladacka_parser, test_start_char_mid_packet_drops_next_command)
{
    const char* const inputs[] = { "::a!", ":a:b!" };

    for (const char* input : inputs) {
        OvladackaParser parser;
        SimulatedUART uart(input);

        zassert_equal(parser.decode(uart), JoystickCommand::NO_COMMAND, "input %s", input);
        zassert_equal(uart.available(), 0, "input %s", input);
    }
}

// The parser keeps its state between calls, so a command split across two
// NUS writes is still decoded.
ZTEST(ovladacka_parser, test_decodes_command_split_across_writes)
{
    OvladackaParser parser;
    SimulatedUART first_write(":a");
    SimulatedUART second_write("!");

    zassert_equal(parser.decode(first_write), JoystickCommand::NO_COMMAND);
    zassert_equal(parser.decode(second_write), JoystickCommand::UP);
}

// At most 10 bytes per call, so a long stream can't hold up the control
// thread; the rest waits for the next call.
ZTEST(ovladacka_parser, test_reads_at_most_ten_bytes_per_call)
{
    OvladackaParser parser;
    SimulatedUART uart("0123456789:a!");

    zassert_equal(parser.decode(uart), JoystickCommand::NO_COMMAND);
    zassert_equal(uart.available(), 3);
    zassert_equal(parser.decode(uart), JoystickCommand::UP);
}

ZTEST_SUITE(ovladacka_parser, NULL, NULL, NULL, NULL, NULL);
