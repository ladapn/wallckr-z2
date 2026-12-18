#ifndef EXTERNAL_COMMAND_DECODER_H
#define EXTERNAL_COMMAND_DECODER_H

#include "InputStreamParser.h"

#include <etl/span.h>

class IRobotIOStream;
struct RobotCommand;

/**
 * Class to decode input binary stream into command in RobotCommand struct
 * format. The stream may carry several protocols at once: every byte read is
 * fed to each of the parsers.
 */
class ExternalCommandDecoder {
    IRobotIOStream& cmd_stream;
    etl::span<InputStreamParser* const> parsers;

    static void apply(JoystickCommand command, RobotCommand& robot_command);

public:
    /**
     * Constructor method
     * @param[in] in_stream stream used as a source for incoming commands
     * @param[in] in_parsers parsers to feed every byte of in_stream to; should
     * two decode a command from the same byte, the earlier one's counts. The
     * span must outlive the decoder.
     */
    ExternalCommandDecoder(IRobotIOStream& in_stream,
        etl::span<InputStreamParser* const> in_parsers)
        : cmd_stream(in_stream)
        , parsers(in_parsers) { };
    /**
     * Read the stream up to and including the next external command, if
     * any, and update the impacted fields of robot_command structure. Bytes
     * after that command, and bytes that arrive during the call, stay in
     * the stream for the next call.
     * @param[out] robot_command structure to hold extracted robot command
     * (desired speed, steering angle etc)
     * @return true if there was a command and thus if any of the fields were
     * updated, false otherwise
     */
    bool check_external_command(RobotCommand& robot_command);
};
#endif // EXTERNAL_COMMAND_DECODER_H
