#include "DabbleParser.h"
#include "ExternalCommandDecoder.h"
#include "MotionConstants.h"
#include "OvladackaParser.h"
#include "RobotCommand.h"
#include "byte_stream.h"

#include <zephyr/ztest.h>

// ExternalCommandDecoder reading one stream with several parsers, as main will
// read the NUS stream with the ovladacka and Dabble parsers.

namespace {

// Start of a Dabble frame.
constexpr uint8_t S = 0xFF;

/**
 * A decoder with both parsers, as main will wire them: ovladacka first,
 * Dabble second, Dabble replying on the command stream.
 */
struct BothProtocols {
    ByteStream& stream;
    OvladackaParser ovladacka;
    DabbleParser dabble { stream };
    InputStreamParser* parsers[2] = { &ovladacka, &dabble };
    ExternalCommandDecoder decoder { stream, parsers };
    RobotCommand command;

    explicit BothProtocols(ByteStream& stream)
        : stream(stream)
    {
    }

    bool check() { return decoder.check_external_command(command); }
};

/**
 * Parser that records the bytes it's fed, and decodes a given command from a
 * given byte.
 */
class RecordingParser : public InputStreamParser {
    uint8_t trigger;
    JoystickCommand command;

public:
    int bytes_fed = 0;
    int last_byte = -1;

    RecordingParser(uint8_t trigger, JoystickCommand command)
        : trigger(trigger)
        , command(command)
    {
    }

    JoystickCommand feed(uint8_t byte) override
    {
        last_byte = byte;
        bytes_fed++;
        return byte == trigger ? command : JoystickCommand::NO_COMMAND;
    }
};

/**
 * Stream that never runs dry, as if bytes kept arriving while they're read:
 * it reports one byte available and has another each time one is read. It
 * gives up after a while so that a decoder that waits for it to run dry
 * fails the test rather than hanging it.
 */
class EndlessStream : public IRobotIOStream {
    static constexpr int GIVE_UP_AFTER = 1000;

public:
    int bytes_read = 0;

    int available() override { return bytes_read < GIVE_UP_AFTER ? 1 : 0; }

    int read() override
    {
        bytes_read++;
        return 'x';
    }

    size_t write(uint8_t) override { return 0; }
    size_t write(etl::span<const uint8_t>) override { return 0; }
};

} // namespace

ZTEST(shared_command_stream, test_decodes_ovladacka)
{
    ByteStream stream { ':', 'a', '!' };
    BothProtocols both(stream);

    zassert_true(both.check());
    zassert_equal(both.command.desired_speed, SPEED_INCREMENT);
}

ZTEST(shared_command_stream, test_decodes_dabble)
{
    ByteStream stream { S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x08, 0x00 };
    BothProtocols both(stream);

    zassert_true(both.check());
    zassert_equal(both.command.desired_servo_angle, SERVO_CENTER - SERVO_INCREMENT);
}

// Commands of both protocols in one stream, one per call, none lost.
ZTEST(shared_command_stream, test_decodes_mixed_stream)
{
    // Ovladacka up, Dabble up, ovladacka right, Dabble right.
    ByteStream stream { ':', 'a', '!', S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x01, 0x00, ':', 'b', '!', S, 0x01, 0x01,
        0x01, 0x02, 0x00, 0x08, 0x00 };
    BothProtocols both(stream);

    int commands = 0;
    while (both.check()) {
        commands++;
    }

    zassert_equal(commands, 4);
    zassert_equal(both.command.desired_speed, 2 * SPEED_INCREMENT);
    zassert_equal(both.command.desired_servo_angle, SERVO_CENTER - 2 * SERVO_INCREMENT);
}

// Dabble's analog stick frames contain ':' (0x3a) and 'a' (0x61), as logged
// from the app. They don't form an ovladacka command, as the framing
// guarantees (each ':' is followed by Dabble's 0x00); this documents that
// claim with real frames.
ZTEST(shared_command_stream, test_dabble_bytes_are_no_ovladacka_command)
{
    ByteStream stream { S, 0x01, 0x02, 0x01, 0x02, 0x00, 0x3a, 0x00, S, 0x01, 0x02, 0x01, 0x02, 0x00, 0x61, 0x00,
        S, 0x01, 0x02, 0x01, 0x02, 0x00, 0x00, 0x00 };
    BothProtocols both(stream);

    zassert_false(both.check());
    zassert_equal(stream.available(), 0);
    zassert_equal(both.command.desired_speed, 0);
}

// The Dabble parser's answer to the board-ID request goes out on the command
// stream.
ZTEST(shared_command_stream, test_dabble_answer_reaches_stream)
{
    ByteStream stream { S, 0x00, 0x03, 0x00, 0x00, 0x00 };
    BothProtocols both(stream);
    const uint8_t expected[] = { S, 0x00, 0x03, 0x01, 0x04, 0x05, 0x01, 0x05, 0x01, 0x00 };

    zassert_false(both.check());
    zassert_equal(stream.output_length, sizeof(expected));
    zassert_mem_equal(stream.output.data(), expected, sizeof(expected));
}

// Both parsers keep their state between calls, so commands split across NUS
// writes are still decoded.
ZTEST(shared_command_stream, test_decodes_commands_split_across_writes)
{
    ByteStream stream { ':', 'a' };
    BothProtocols both(stream);

    zassert_false(both.check());

    stream = ByteStream { '!', S, 0x01, 0x01 };
    zassert_true(both.check());
    zassert_false(both.check());

    stream = ByteStream { 0x01, 0x02, 0x00, 0x02, 0x00 };
    zassert_true(both.check());

    // Ovladacka up, then Dabble down.
    zassert_equal(both.command.desired_speed, 0);
}

// It returns at the first command; the rest waits for the next call.
ZTEST(shared_command_stream, test_returns_after_first_command)
{
    ByteStream stream { ':', 'a', '!', ':', 'b', '!' };
    BothProtocols both(stream);

    zassert_true(both.check());
    zassert_equal(stream.available(), 3);
    zassert_equal(both.command.desired_servo_angle, SERVO_CENTER);
}

// Every byte reaches every parser, also the one an earlier parser decodes a
// command from, so the later ones don't lose their place. Real protocols
// can't show this (a Dabble frame can't hold a whole ovladacka command), so
// this uses parsers that record what they're fed.
ZTEST(shared_command_stream, test_every_byte_reaches_every_parser)
{
    RecordingParser first('x', JoystickCommand::UP);
    RecordingParser second('y', JoystickCommand::DOWN);
    InputStreamParser* parsers[] = { &first, &second };
    ByteStream stream { 'a', 'x', 'b' };
    ExternalCommandDecoder decoder(stream, parsers);
    RobotCommand command;

    zassert_true(decoder.check_external_command(command));
    zassert_equal(second.bytes_fed, 2);
    zassert_equal(second.last_byte, 'x');
    zassert_equal(stream.available(), 1);
}

// Should two parsers decode a command from the same byte, the earlier one's
// counts.
ZTEST(shared_command_stream, test_earlier_parser_wins_on_same_byte)
{
    RecordingParser first('x', JoystickCommand::UP);
    RecordingParser second('x', JoystickCommand::DOWN);
    InputStreamParser* parsers[] = { &first, &second };
    ByteStream stream { 'x' };
    ExternalCommandDecoder decoder(stream, parsers);
    RobotCommand command;

    zassert_true(decoder.check_external_command(command));
    zassert_equal(command.desired_speed, SPEED_INCREMENT);
    zassert_equal(second.bytes_fed, 1);
}

// A call reads only the bytes there when it starts, so it ends even if bytes
// keep arriving without forming a command.
ZTEST(shared_command_stream, test_ends_while_bytes_keep_arriving)
{
    EndlessStream stream;
    OvladackaParser ovladacka;
    InputStreamParser* parsers[] = { &ovladacka };
    ExternalCommandDecoder decoder(stream, parsers);
    RobotCommand command;

    zassert_false(decoder.check_external_command(command));
    zassert_equal(stream.bytes_read, 1);
}

ZTEST_SUITE(shared_command_stream, NULL, NULL, NULL, NULL, NULL);
