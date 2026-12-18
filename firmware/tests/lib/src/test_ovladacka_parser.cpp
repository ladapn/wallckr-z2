#include "OvladackaParser.h"

#include <zephyr/ztest.h>

namespace {
// Feed every character of input to the parser; return the first command it
// decoded, or NO_COMMAND.
JoystickCommand feed(OvladackaParser& parser, const char* input)
{
    auto first = JoystickCommand::NO_COMMAND;
    for (const char* c = input; *c != '\0'; c++) {
        auto command = parser.feed(static_cast<uint8_t>(*c));
        if (first == JoystickCommand::NO_COMMAND) {
            first = command;
        }
    }
    return first;
}

} // namespace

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

        zassert_equal(feed(parser, c.input), c.command, "input %s", c.input);
    }
}

ZTEST(ovladacka_parser, test_skips_bytes_before_start)
{
    OvladackaParser parser;
    // The stray "a!" differs from the command after ':', so decoding it
    // would show.
    zassert_equal(feed(parser, "xa!:b!"), JoystickCommand::RIGHT);
}

// Only 'a' to 'h' are commands; anything else drops the packet.
ZTEST(ovladacka_parser, test_rejects_command_outside_a_to_h)
{
    const char* const inputs[] = { ":A!", ":i!", ":`!", ":!!" };

    for (const char* input : inputs) {
        OvladackaParser parser;

        zassert_equal(feed(parser, input), JoystickCommand::NO_COMMAND, "input %s", input);
    }
}

ZTEST(ovladacka_parser, test_recovers_after_rejected_command)
{
    OvladackaParser parser;

    zassert_equal(feed(parser, ":z!:b!"), JoystickCommand::RIGHT);
}

ZTEST(ovladacka_parser, test_drops_command_without_ack)
{
    OvladackaParser parser;

    zassert_equal(feed(parser, ":a?:b!"), JoystickCommand::RIGHT);
}

// A start character in the middle of a packet doesn't start a new one: it is
// taken as the bad command or ACK byte, and the command after it is lost.
// ovladacka always sends whole packets, so this is v1's behavior, kept.
ZTEST(ovladacka_parser, test_start_char_mid_packet_drops_next_command)
{
    const char* const inputs[] = { "::a!", ":a:b!" };

    for (const char* input : inputs) {
        OvladackaParser parser;

        zassert_equal(feed(parser, input), JoystickCommand::NO_COMMAND, "input %s", input);
    }
}

// The parser keeps its state between calls, so a command split across two
// NUS writes is still decoded.
ZTEST(ovladacka_parser, test_decodes_command_split_across_writes)
{
    OvladackaParser parser;

    zassert_equal(feed(parser, ":a"), JoystickCommand::NO_COMMAND);
    zassert_equal(feed(parser, "!"), JoystickCommand::UP);
}

// The command comes with its ACK byte, not before.
ZTEST(ovladacka_parser, test_command_completes_on_ack)
{
    OvladackaParser parser;

    zassert_equal(parser.feed(':'), JoystickCommand::NO_COMMAND);
    zassert_equal(parser.feed('a'), JoystickCommand::NO_COMMAND);
    zassert_equal(parser.feed('!'), JoystickCommand::UP);
}

ZTEST_SUITE(ovladacka_parser, NULL, NULL, NULL, NULL, NULL);
