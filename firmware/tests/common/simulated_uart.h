#ifndef SIMULATED_UART_H
#define SIMULATED_UART_H

#include "IRobotIOStream.h"

#include <string.h>

/**
 * This is a mock uart class created for testing purposes. It contains fixed
 * sized buffer: writes append to it, and consecutive calls to read() return
 * its bytes in order, so a test can capture several packets and read them
 * back.
 */
class SimulatedUART : public IRobotIOStream {
    static const int buffer_len_max = 100;
    uint8_t buffer[buffer_len_max];
    int buffer_index = 0;
    int data_len = 0;

public:
    SimulatedUART() { }
    /**
     * Constructor method
     * @param[in] in c-style string to feed internal buffer
     * @param[in] len length of the string
     */
    SimulatedUART(char* in, int len)
    {
        write(etl::span<const uint8_t>(reinterpret_cast<const uint8_t*>(in), len));
    }

    /**
     * Constructor method
     * @param[in] in c-style string to feed internal buffer, without its
     * terminating '\0'
     */
    explicit SimulatedUART(const char* in)
    {
        write(etl::span<const uint8_t>(reinterpret_cast<const uint8_t*>(in), strlen(in)));
    }

    /**
     * Return number of items still available in internal buffer
     */
    int available(void) override { return data_len - buffer_index; }

    /**
     * Read next byte from internal buffer, 0 to 255; if end of data in buffer
     * is reached, return 0
     */
    int read(void) override
    {
        if (buffer_index < data_len) {
            return buffer[buffer_index++];
        } else {
            return 0;
        }
    }

    /**
     * Append one byte to internal buffer
     * @param c byte to be written
     * @return 1, or 0 if the buffer is full
     */
    size_t write(uint8_t c) override
    {
        return write(etl::span<const uint8_t>(&c, 1));
    }

    /**
     * Append to internal buffer; what doesn't fit is dropped
     * @param data data to be written
     * @return number of bytes written
     */
    size_t write(etl::span<const uint8_t> data) override
    {
        size_t written = 0;
        for (auto byte : data) {
            if (data_len == buffer_len_max) {
                break;
            }
            buffer[data_len++] = byte;
            written++;
        }

        return written;
    }
};

#endif // SIMULATED_UART_H
