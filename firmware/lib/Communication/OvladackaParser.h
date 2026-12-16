#ifndef OVLADACKA_PARSER_H
#define OVLADACKA_PARSER_H

#include "InputStreamParser.h"

enum class OvladackaParserState : uint8_t {
    WAITING_FOR_START = 0,
    WAITING_FOR_CMD,
    WAITING_FOR_ACK
};

/**
 * Implementation of communication protocol used by ovladacka tool
 */
class OvladackaParser : public InputStreamParser {
    OvladackaParserState state = OvladackaParserState::WAITING_FOR_START;
    const char START_CHAR = ':';
    const char ACK_CHAR = '!';
    char cmd_char = 0;

public:
    /**
     * Take the next byte of an ovladacka command (":<a-h>!")
     * @param byte the byte read
     * @return the command this byte completes, in JoystickCommand format, or
     * JoystickCommand::NO_COMMAND
     */
    JoystickCommand feed(uint8_t byte) override
    {
        auto current = static_cast<char>(byte);

        switch (state) {
        case OvladackaParserState::WAITING_FOR_START:
            if (current == START_CHAR) {
                state = OvladackaParserState::WAITING_FOR_CMD;
            }
            break;
        case OvladackaParserState::WAITING_FOR_CMD:
            if (is_allowed_cmd_char(current)) {
                state = OvladackaParserState::WAITING_FOR_ACK;
                cmd_char = current;
            } else {
                state = OvladackaParserState::WAITING_FOR_START;
            }
            break;
        case OvladackaParserState::WAITING_FOR_ACK:
            state = OvladackaParserState::WAITING_FOR_START;
            if (current == ACK_CHAR) {
                return input_to_joystick_command(cmd_char);
            }
            break;
        }

        return JoystickCommand::NO_COMMAND;
    }
};

#endif
