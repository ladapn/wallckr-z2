#include "ExternalCommandDecoder.h"
#include "IRobotIOStream.h"
#include "MotionConstants.h"
#include "RobotCommand.h"

bool ExternalCommandDecoder::check_external_command(
    RobotCommand& robot_command)
{
    // Only the bytes there when the call starts, so it ends even if bytes
    // keep arriving; later ones wait for the next call.
    for (int pending = cmd_stream.available(); pending > 0; pending--) {
        int current = cmd_stream.read();
        if (current < 0) {
            break;
        }

        // Every parser gets every byte, also the one another parser decodes
        // a command from, so none loses its place in its own protocol.
        auto command = JoystickCommand::NO_COMMAND;
        for (auto* parser : parsers) {
            auto decoded = parser->feed(static_cast<uint8_t>(current));
            if (command == JoystickCommand::NO_COMMAND) {
                command = decoded;
            }
        }

        // Stop at the command: further bytes may hold another one, which
        // the next call applies on top of this one.
        if (command != JoystickCommand::NO_COMMAND) {
            apply(command, robot_command);
            return true;
        }
    }

    return false;
}

void ExternalCommandDecoder::apply(JoystickCommand incoming_cmd, RobotCommand& robot_command)
{
    switch (incoming_cmd) {
    case JoystickCommand::UP:
        if (robot_command.desired_speed + SPEED_INCREMENT <= MAX_SPEED) {
            robot_command.desired_speed += SPEED_INCREMENT;
        }
        break;
    case JoystickCommand::DOWN:
        if (robot_command.desired_speed - SPEED_INCREMENT >= -MAX_SPEED) {
            robot_command.desired_speed -= SPEED_INCREMENT;
        }
        break;
    case JoystickCommand::RIGHT:
        if (robot_command.desired_servo_angle - SERVO_INCREMENT >= SERVO_MIN_RIGHT) {
            robot_command.desired_servo_angle -= SERVO_INCREMENT;
        }
        break;
    case JoystickCommand::LEFT:
        if (robot_command.desired_servo_angle + SERVO_INCREMENT <= SERVO_MAX_LEFT) {
            robot_command.desired_servo_angle += SERVO_INCREMENT;
        }
        break;
    case JoystickCommand::UP_TRIANGLE:
        robot_command.desired_servo_angle = SERVO_CENTER;
        break;
    case JoystickCommand::RIGHT_CIRCLE:
        robot_command.enable_automatic_operation = !robot_command.enable_automatic_operation;
        break;
    default:
        robot_command.desired_speed = 0;
    }
}
