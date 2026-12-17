#ifndef BYTE_STREAM_H
#define BYTE_STREAM_H

#include "IRobotIOStream.h"

#include <etl/array.h>

/**
 * Byte stream for the parser tests: reads back the bytes it was given, -1
 * once they run out, and keeps what the parser writes separately.
 */
class ByteStream : public IRobotIOStream {
    etl::array<uint8_t, 64> input { };
    size_t input_length = 0;
    size_t position = 0;

public:
    etl::array<uint8_t, 32> output { };
    size_t output_length = 0;

    template <typename... Bytes>
    explicit ByteStream(Bytes... bytes)
        : input { static_cast<uint8_t>(bytes)... }
        , input_length(sizeof...(bytes))
    {
    }

    int available() override { return static_cast<int>(input_length - position); }

    int read() override { return position < input_length ? input[position++] : -1; }

    size_t write(uint8_t c) override
    {
        if (output_length == output.size()) {
            return 0;
        }
        output[output_length++] = c;
        return 1;
    }

    size_t write(etl::span<const uint8_t> data) override
    {
        size_t written = 0;
        for (auto byte : data) {
            written += write(byte);
        }
        return written;
    }
};

#endif // BYTE_STREAM_H
