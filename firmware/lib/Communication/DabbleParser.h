#ifndef DABBLE_PARSER_H
#define DABBLE_PARSER_H

#include "IRobotIOStream.h"
#include "InputStreamParser.h"

#include <etl/array.h>

/**
 * Commands from the Gamepad module of STEMpedia's Dabble phone app.
 *
 * Dabble sends frames of
 *   0xFF, module, function, argument count, then per argument its length and
 *   bytes, then 0x00.
 * A frame without arguments carries a zero length byte before the final 0x00,
 * as Dabble's Arduino library expects.
 *
 * A Gamepad frame (module 0x01) has one 2-byte argument: the buttons (Start,
 * Select, triangle, circle, cross, square in bits 0-5), then the d-pad (up,
 * down, left, right in bits 0-3) in digital mode (function 0x01). In analog
 * and accelerometer mode (functions 0x02, 0x03) the second byte holds the
 * stick instead, so only the buttons are read there.
 *
 * Dabble sends the buttons' state on every press and release, and nothing
 * while a button is held. So a command is a button that is pressed in a frame
 * but wasn't in the previous one; holding it gives a single command, as a tap
 * in ovladacka does. Start and Select have no command.
 *
 * Frames of other modules (Terminal, Sensors, ...) are dropped unread.
 *
 * Dabble asks for the board's identity after connecting (module 0x00,
 * function 0x03); the parser answers it as Dabble's ESP32 library does for an
 * unknown board, so the app doesn't wait for an answer. As the request comes
 * with every connection, it also clears the button state.
 */
class DabbleParser : public InputStreamParser {
    enum class State : uint8_t {
        WAITING_FOR_START = 0,
        WAITING_FOR_MODULE,
        WAITING_FOR_FUNCTION,
        WAITING_FOR_ARG_COUNT,
        WAITING_FOR_ARG_LENGTH,
        IN_ARG_DATA,
        WAITING_FOR_END
    };

    static constexpr uint8_t START_OF_FRAME = 0xFF;
    static constexpr uint8_t END_OF_FRAME = 0x00;

    static constexpr uint8_t DABBLE_MODULE = 0x00;
    static constexpr uint8_t BOARD_ID_REQUEST = 0x03;

    static constexpr uint8_t GAMEPAD_MODULE = 0x01;
    static constexpr uint8_t GAMEPAD_DIGITAL = 0x01;
    static constexpr uint8_t GAMEPAD_ANALOG = 0x02;
    static constexpr uint8_t GAMEPAD_ACCELEROMETER = 0x03;

    // Buttons in the low byte, d-pad in the high byte of a 16-bit state.
    static constexpr uint16_t TRIANGLE = 1 << 2;
    static constexpr uint16_t CIRCLE = 1 << 3;
    static constexpr uint16_t CROSS = 1 << 4;
    static constexpr uint16_t SQUARE = 1 << 5;
    static constexpr uint16_t UP = 1 << 8;
    static constexpr uint16_t DOWN = 1 << 9;
    static constexpr uint16_t LEFT = 1 << 10;
    static constexpr uint16_t RIGHT = 1 << 11;

    struct ButtonCommand {
        uint16_t button;
        JoystickCommand command;
    };

    // If one frame presses several buttons, only the first one in this order
    // counts. Stop comes first. The app reports one button per frame, so
    // this is unlikely to happen.
    static constexpr etl::array<ButtonCommand, 8> BUTTON_COMMANDS { {
        { .button = CROSS, .command = JoystickCommand::DOWN_X },
        { .button = SQUARE, .command = JoystickCommand::LEFT_SQUARE },
        { .button = UP, .command = JoystickCommand::UP },
        { .button = DOWN, .command = JoystickCommand::DOWN },
        { .button = LEFT, .command = JoystickCommand::LEFT },
        { .button = RIGHT, .command = JoystickCommand::RIGHT },
        { .button = TRIANGLE, .command = JoystickCommand::UP_TRIANGLE },
        { .button = CIRCLE, .command = JoystickCommand::RIGHT_CIRCLE },
    } };

    // Dabble's ESP32 library's answer for a board it doesn't know: board
    // 0x05 ("other"), then what look like its version (1.5.1).
    static constexpr etl::array<uint8_t, 10> BOARD_ID_RESPONSE {
        START_OF_FRAME, DABBLE_MODULE, BOARD_ID_REQUEST, 1, 4, 0x05, 1, 5, 1, END_OF_FRAME
    };

    // Frames outside these limits are dropped, as Dabble's ESP32 library does, so
    // a byte read out of place (after RX overflow) can't swallow a long run
    // of frames as a huge argument. Limits from the library, for the two
    // modules read here.
    static constexpr uint8_t MAX_FUNCTION = 3;
    static constexpr uint8_t MAX_ARG_COUNT = 1;
    static constexpr uint8_t MAX_DABBLE_ARG_LENGTH = 5;
    static constexpr uint8_t MAX_GAMEPAD_ARG_LENGTH = 2;

    State state = State::WAITING_FOR_START;
    uint8_t module = 0;
    uint8_t function = 0;
    uint8_t arg_count = 0;
    uint8_t arg_index = 0;
    uint8_t arg_length = 0;
    uint8_t arg_position = 0;
    // The first two bytes of the first argument, all a Gamepad frame has.
    etl::array<uint8_t, 2> first_arg { };
    uint8_t first_arg_length = 0;

    uint16_t pressed = 0;

    /**
     * Take the next byte of a frame
     * @return true if it completed a frame
     */
    bool take(uint8_t byte)
    {
        switch (state) {
        case State::WAITING_FOR_START:
            if (byte == START_OF_FRAME) {
                state = State::WAITING_FOR_MODULE;
            }
            return false;
        case State::WAITING_FOR_MODULE:
            if (byte != DABBLE_MODULE && byte != GAMEPAD_MODULE) {
                return drop_frame(byte);
            }
            module = byte;
            state = State::WAITING_FOR_FUNCTION;
            return false;
        case State::WAITING_FOR_FUNCTION:
            if (byte > MAX_FUNCTION) {
                return drop_frame(byte);
            }
            function = byte;
            state = State::WAITING_FOR_ARG_COUNT;
            return false;
        case State::WAITING_FOR_ARG_COUNT:
            if (byte > MAX_ARG_COUNT) {
                return drop_frame(byte);
            }
            arg_count = byte;
            arg_index = 0;
            first_arg_length = 0;
            state = State::WAITING_FOR_ARG_LENGTH;
            return false;
        case State::WAITING_FOR_ARG_LENGTH:
            // A zero length ends the arguments; a frame without any has one.
            if (byte == 0) {
                state = State::WAITING_FOR_END;
            } else if (arg_count == 0
                || byte > (module == DABBLE_MODULE ? MAX_DABBLE_ARG_LENGTH : MAX_GAMEPAD_ARG_LENGTH)) {
                // A length when no arguments were announced, or too long.
                return drop_frame(byte);
            } else {
                arg_length = byte;
                arg_position = 0;
                state = State::IN_ARG_DATA;
            }
            return false;
        case State::IN_ARG_DATA:
            if (arg_index == 0 && arg_position < first_arg.size()) {
                first_arg[arg_position] = byte;
                first_arg_length = arg_position + 1;
            }
            if (++arg_position == arg_length) {
                state = (++arg_index >= arg_count) ? State::WAITING_FOR_END : State::WAITING_FOR_ARG_LENGTH;
            }
            return false;
        case State::WAITING_FOR_END:
            if (byte == END_OF_FRAME) {
                state = State::WAITING_FOR_START;
                return true;
            }
            return drop_frame(byte);
        }

        return false;
    }

    /**
     * Drop the frame being read; the byte that ended it may start the next.
     * @return false, as no frame was completed
     */
    bool drop_frame(uint8_t byte)
    {
        state = (byte == START_OF_FRAME) ? State::WAITING_FOR_MODULE : State::WAITING_FOR_START;
        return false;
    }

    /**
     * Act on a complete frame
     * @return the command it carries, if any
     */
    JoystickCommand process_frame(IRobotIOStream& stream)
    {
        if (module == DABBLE_MODULE && function == BOARD_ID_REQUEST) {
            // The app asks this right after connecting. A button held when
            // the last connection dropped never sent its release, so forget
            // it: its next press must count.
            pressed = 0;
            stream.write(BOARD_ID_RESPONSE);
            return JoystickCommand::NO_COMMAND;
        }

        if (module != GAMEPAD_MODULE || first_arg_length < first_arg.size()) {
            return JoystickCommand::NO_COMMAND;
        }

        uint16_t now_pressed = first_arg[0];
        if (function == GAMEPAD_DIGITAL) {
            now_pressed |= static_cast<uint16_t>(first_arg[1] << 8);
        } else if (function != GAMEPAD_ANALOG && function != GAMEPAD_ACCELEROMETER) {
            return JoystickCommand::NO_COMMAND;
        }

        uint16_t newly_pressed = now_pressed & ~pressed;
        pressed = now_pressed;

        for (const auto& entry : BUTTON_COMMANDS) {
            if (newly_pressed & entry.button) {
                return entry.command;
            }
        }
        return JoystickCommand::NO_COMMAND;
    }

public:
    /**
     * Decode Dabble Gamepad frames into JoystickCommand format
     * @param input_stream stream to receive frames from; the answer to a
     * board-ID request is written to it
     * @return the first command decoded, or JoystickCommand::NO_COMMAND if no
     * frame with a newly pressed button was present; bytes after that frame
     * stay in the stream for the next call
     */
    JoystickCommand decode(IRobotIOStream& input_stream) override
    {
        while (input_stream.available()) {
            int current = input_stream.read();
            if (current < 0) {
                break;
            }

            if (take(static_cast<uint8_t>(current))) {
                auto command = process_frame(input_stream);
                if (command != JoystickCommand::NO_COMMAND) {
                    return command;
                }
            }
        }

        return JoystickCommand::NO_COMMAND;
    }
};

#endif // DABBLE_PARSER_H
