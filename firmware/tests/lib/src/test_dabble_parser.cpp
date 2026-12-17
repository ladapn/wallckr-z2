#include "DabbleParser.h"
#include "byte_stream.h"

#include <zephyr/ztest.h>

namespace {

// Start of frame.
constexpr uint8_t S = 0xFF;

// Feed the parser the stream's bytes up to and including the first command,
// as ExternalCommandDecoder does; the rest stays in the stream.
JoystickCommand decode(DabbleParser& parser, ByteStream& stream)
{
    while (stream.available() > 0) {
        auto command = parser.feed(static_cast<uint8_t>(stream.read()));
        if (command != JoystickCommand::NO_COMMAND) {
            return command;
        }
    }
    return JoystickCommand::NO_COMMAND;
}

// Feed one Gamepad frame (as logged from the app) and return the command.
JoystickCommand decode_frame(DabbleParser& parser, uint8_t function, uint8_t buttons, uint8_t second)
{
    ByteStream stream { S, 0x01, function, 0x01, 0x02, buttons, second, 0x00 };
    return decode(parser, stream);
}

JoystickCommand press_digital(DabbleParser& parser, uint8_t buttons, uint8_t dpad)
{
    return decode_frame(parser, 0x01, buttons, dpad);
}

} // namespace

ZTEST(dabble_parser, test_decodes_every_mapped_button)
{
    ByteStream replies;
    struct {
        uint8_t buttons;
        uint8_t dpad;
        JoystickCommand command;
    } const cases[] = {
        { 0x00, 0x01, JoystickCommand::UP },
        { 0x00, 0x02, JoystickCommand::DOWN },
        { 0x00, 0x04, JoystickCommand::LEFT },
        { 0x00, 0x08, JoystickCommand::RIGHT },
        { 0x04, 0x00, JoystickCommand::UP_TRIANGLE },
        { 0x08, 0x00, JoystickCommand::RIGHT_CIRCLE },
        { 0x10, 0x00, JoystickCommand::DOWN_X },
        { 0x20, 0x00, JoystickCommand::LEFT_SQUARE },
    };

    for (const auto& c : cases) {
        DabbleParser parser(replies);

        zassert_equal(press_digital(parser, c.buttons, c.dpad), c.command, "buttons 0x%02x, d-pad 0x%02x",
            c.buttons, c.dpad);
    }
}

ZTEST(dabble_parser, test_start_and_select_give_no_command)
{
    ByteStream replies;
    DabbleParser parser(replies);

    zassert_equal(press_digital(parser, 0x01, 0x00), JoystickCommand::NO_COMMAND);
    zassert_equal(press_digital(parser, 0x02, 0x00), JoystickCommand::NO_COMMAND);
}

// Each press and release is a frame; only the press is a command.
ZTEST(dabble_parser, test_release_gives_no_command)
{
    ByteStream replies;
    DabbleParser parser(replies);

    zassert_equal(press_digital(parser, 0x00, 0x01), JoystickCommand::UP);
    zassert_equal(press_digital(parser, 0x00, 0x00), JoystickCommand::NO_COMMAND);
    zassert_equal(press_digital(parser, 0x00, 0x00), JoystickCommand::NO_COMMAND);
}

// The same state again (e.g. a repeated frame) is no new press.
ZTEST(dabble_parser, test_held_button_gives_one_command)
{
    ByteStream replies;
    DabbleParser parser(replies);

    zassert_equal(press_digital(parser, 0x00, 0x01), JoystickCommand::UP);
    zassert_equal(press_digital(parser, 0x00, 0x01), JoystickCommand::NO_COMMAND);
}

ZTEST(dabble_parser, test_tapping_again_repeats_command)
{
    ByteStream replies;
    DabbleParser parser(replies);

    zassert_equal(press_digital(parser, 0x00, 0x01), JoystickCommand::UP);
    zassert_equal(press_digital(parser, 0x00, 0x00), JoystickCommand::NO_COMMAND);
    zassert_equal(press_digital(parser, 0x00, 0x01), JoystickCommand::UP);
}

// Two buttons together, as the app sent them: the second press replaces the
// first in the frame, and both are commands.
ZTEST(dabble_parser, test_second_button_while_first_held)
{
    ByteStream replies;
    DabbleParser parser(replies);

    zassert_equal(press_digital(parser, 0x04, 0x00), JoystickCommand::UP_TRIANGLE);
    zassert_equal(press_digital(parser, 0x20, 0x00), JoystickCommand::LEFT_SQUARE);
}

// Should one frame press several buttons, stop wins and the others are
// dropped, not decoded later.
ZTEST(dabble_parser, test_several_new_buttons_give_stop_first)
{
    ByteStream replies;
    DabbleParser parser(replies);

    zassert_equal(press_digital(parser, 0x14, 0x01), JoystickCommand::DOWN_X);
    zassert_equal(press_digital(parser, 0x14, 0x01), JoystickCommand::NO_COMMAND);
}

// In analog mode the second byte is the stick (angle and radius), which
// shares the d-pad's bits; it must not read as the d-pad.
ZTEST(dabble_parser, test_analog_stick_is_not_dpad)
{
    ByteStream replies;
    const uint8_t sticks[] = { 0x01, 0x36, 0x3a, 0x66, 0x8e, 0xbe };

    for (auto stick : sticks) {
        DabbleParser parser(replies);

        zassert_equal(decode_frame(parser, 0x02, 0x00, stick), JoystickCommand::NO_COMMAND, "stick 0x%02x",
            stick);
        zassert_equal(decode_frame(parser, 0x03, 0x00, stick), JoystickCommand::NO_COMMAND, "stick 0x%02x",
            stick);
    }
}

ZTEST(dabble_parser, test_buttons_count_in_analog_mode)
{
    ByteStream replies;
    DabbleParser parser(replies);

    zassert_equal(decode_frame(parser, 0x02, 0x10, 0x35), JoystickCommand::DOWN_X);
}

// Switching from digital to analog mode drops the d-pad state, so a d-pad
// press after switching back is a new command.
ZTEST(dabble_parser, test_dpad_after_analog_mode_is_new_press)
{
    ByteStream replies;
    DabbleParser parser(replies);

    zassert_equal(press_digital(parser, 0x00, 0x01), JoystickCommand::UP);
    zassert_equal(decode_frame(parser, 0x02, 0x00, 0x35), JoystickCommand::NO_COMMAND);
    zassert_equal(press_digital(parser, 0x00, 0x01), JoystickCommand::UP);
}

// The app's first frame after connecting, as logged: no arguments, so a zero
// length byte, then the end byte. It's answered as the ESP32 library does.
ZTEST(dabble_parser, test_answers_board_id_request)
{
    ByteStream replies;
    DabbleParser parser(replies);
    ByteStream stream { S, 0x00, 0x03, 0x00, 0x00, 0x00 };
    const uint8_t expected[] = { S, 0x00, 0x03, 0x01, 0x04, 0x05, 0x01, 0x05, 0x01, 0x00 };

    zassert_equal(decode(parser, stream), JoystickCommand::NO_COMMAND);
    zassert_equal(replies.output_length, sizeof(expected));
    zassert_mem_equal(replies.output.data(), expected, sizeof(expected));
    zassert_equal(stream.available(), 0);
}

ZTEST(dabble_parser, test_writes_nothing_for_gamepad_frames)
{
    ByteStream replies;
    DabbleParser parser(replies);
    ByteStream stream { S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x01, 0x00 };

    zassert_equal(decode(parser, stream), JoystickCommand::UP);
    zassert_equal(replies.output_length, 0);
}

ZTEST(dabble_parser, test_ignores_other_modules)
{
    ByteStream replies;
    DabbleParser parser(replies);
    // Terminal module (0x02), one 3-byte argument, then a Gamepad press.
    ByteStream stream { S, 0x02, 0x01, 0x01, 0x03, 'a', 'b', 'c', 0x00, S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02,
        0x00 };

    zassert_equal(decode(parser, stream), JoystickCommand::DOWN);
    zassert_equal(replies.output_length, 0);
}

ZTEST(dabble_parser, test_ignores_gamepad_frame_with_short_argument)
{
    ByteStream replies;
    DabbleParser parser(replies);
    ByteStream stream { S, 0x01, 0x01, 0x01, 0x01, 0x10, 0x00 };

    zassert_equal(decode(parser, stream), JoystickCommand::NO_COMMAND);
    zassert_equal(stream.available(), 0);
}

ZTEST(dabble_parser, test_skips_bytes_before_start)
{
    ByteStream replies;
    DabbleParser parser(replies);
    ByteStream stream { 0x00, 0x01, ':', 'a', '!', S, 0x01, 0x01, 0x01, 0x02, 0x08, 0x00, 0x00 };

    zassert_equal(decode(parser, stream), JoystickCommand::RIGHT_CIRCLE);
}

// A frame whose end byte isn't 0x00 is dropped; if that byte is a start
// byte, the next frame begins there.
ZTEST(dabble_parser, test_drops_frame_with_bad_end_byte)
{
    ByteStream replies;
    DabbleParser parser(replies);
    ByteStream bad_end { S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x01, 0x07 };
    ByteStream next_frame_at_end { S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x01, S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02,
        0x00 };

    zassert_equal(decode(parser, bad_end), JoystickCommand::NO_COMMAND);
    zassert_equal(decode(parser, next_frame_at_end), JoystickCommand::DOWN);
}

// The parser keeps its state between calls, so a frame split across two NUS
// writes is still decoded.
ZTEST(dabble_parser, test_decodes_frame_split_across_writes)
{
    ByteStream replies;
    DabbleParser parser(replies);
    ByteStream first_write { S, 0x01, 0x01, 0x01 };
    ByteStream second_write { 0x02, 0x00, 0x04, 0x00 };

    zassert_equal(decode(parser, first_write), JoystickCommand::NO_COMMAND);
    zassert_equal(decode(parser, second_write), JoystickCommand::LEFT);
}

// The parser keeps its place after a command, so the frames after it decode
// on the next call (decode() stops at a command, as ExternalCommandDecoder
// does).
ZTEST(dabble_parser, test_returns_after_first_command)
{
    ByteStream replies;
    DabbleParser parser(replies);
    ByteStream stream { S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x01, 0x00, S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x00, 0x00,
        S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x08, 0x00 };

    zassert_equal(decode(parser, stream), JoystickCommand::UP);
    zassert_equal(stream.available(), 16);
    zassert_equal(decode(parser, stream), JoystickCommand::RIGHT);
    zassert_equal(stream.available(), 0);
}

// Priority among several new buttons in one frame: the stops, then the d-pad,
// then triangle and circle.
ZTEST(dabble_parser, test_priority_after_stop)
{
    ByteStream replies;
    DabbleParser square_and_up(replies);
    DabbleParser up_and_triangle(replies);

    zassert_equal(press_digital(square_and_up, 0x20, 0x01), JoystickCommand::LEFT_SQUARE);
    zassert_equal(press_digital(up_and_triangle, 0x04, 0x01), JoystickCommand::UP);
}

// A dropped frame doesn't change the button state, so the next good press is
// still new.
ZTEST(dabble_parser, test_dropped_frame_keeps_button_state)
{
    ByteStream replies;
    DabbleParser parser(replies);
    ByteStream bad_end { S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x01, 0x07 };

    zassert_equal(decode(parser, bad_end), JoystickCommand::NO_COMMAND);
    zassert_equal(press_digital(parser, 0x00, 0x01), JoystickCommand::UP);
}

// Frames outside the library's limits are dropped, and the next frame is
// still decoded. Each case is built so that, without its check, the frame
// would be read further and swallow the start of the next one (or decode as
// a command), so the test fails if the check is removed.
ZTEST(dabble_parser, test_drops_frames_outside_limits)
{
    ByteStream replies;
    struct {
        const char* name;
        ByteStream stream;
    } cases[] = {
        // Another module (Terminal): its argument would take the next
        // frame's 0xFF.
        { "other module", ByteStream { S, 0x02, 0x01, 0x01, 0x02, S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02, 0x00 } },
        // Function 4: the 2-byte argument would take the next frame's 0xFF.
        { "unknown function",
            ByteStream { S, 0x01, 0x04, 0x01, 0x02, 0x00, S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02, 0x00 } },
        // Two arguments would decode as an UP press.
        { "two arguments",
            ByteStream { S, 0x01, 0x01, 0x02, 0x02, 0x00, 0x01, 0x01, 0x00, 0x00, S, 0x01, 0x01, 0x01, 0x02, 0x00,
                0x02, 0x00 } },
        // A 3-byte Gamepad argument would decode as an UP press.
        { "long Gamepad argument",
            ByteStream { S, 0x01, 0x01, 0x01, 0x03, 0x00, 0x01, 0x00, 0x00, S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02,
                0x00 } },
        // A 6-byte Dabble argument would take the whole next frame.
        { "long Dabble argument",
            ByteStream { S, 0x00, 0x03, 0x01, 0x06, S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02, 0x00 } },
        // No arguments announced, yet a length: would decode as an UP press.
        { "length without arguments",
            ByteStream { S, 0x01, 0x01, 0x00, 0x02, 0x00, 0x01, 0x00, S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02,
                0x00 } },
    };

    for (auto& c : cases) {
        DabbleParser parser(replies);

        zassert_equal(decode(parser, c.stream), JoystickCommand::DOWN, "%s", c.name);
        zassert_equal(replies.output_length, 0, "%s", c.name);
    }
}

// A start byte read as an argument length (bytes lost to RX overflow) drops
// that frame and starts the next one, rather than swallowing 255 bytes.
ZTEST(dabble_parser, test_start_byte_as_length_starts_next_frame)
{
    ByteStream replies;
    DabbleParser parser(replies);
    ByteStream stream { S, 0x01, 0x01, 0x01, S, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02, 0x00 };

    zassert_equal(decode(parser, stream), JoystickCommand::DOWN);
}

// A button held when the link dropped never sends its release. The app's
// board-ID request on the next connection clears it, so pressing that button
// again counts.
ZTEST(dabble_parser, test_board_id_request_clears_held_buttons)
{
    ByteStream replies;
    DabbleParser parser(replies);
    ByteStream board_id_request { S, 0x00, 0x03, 0x00, 0x00, 0x00 };

    zassert_equal(press_digital(parser, 0x10, 0x00), JoystickCommand::DOWN_X);
    zassert_equal(decode(parser, board_id_request), JoystickCommand::NO_COMMAND);
    zassert_equal(press_digital(parser, 0x10, 0x00), JoystickCommand::DOWN_X);
}

ZTEST_SUITE(dabble_parser, NULL, NULL, NULL, NULL, NULL);
