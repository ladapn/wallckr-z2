#include "RobotPackets.h"
#include "RobotPrinter.h"
#include "simulated_uart.h"

#include <zephyr/ztest.h>

ZTEST(robot_packets, test_status_packet)
{
    // Every byte differs, so a swapped or misplaced byte shows.
    const uint32_t CURRENT_TICK = 0x04030201;
    const uint32_t VERSION_ID = 0x08070605;
    const uint16_t BATTERY_VOLTAGE = 0x0A09;
    const uint16_t TOTAL_CURRENT = 0x0C0B;
    const uint16_t MOTOR_CURRENT = 0x0E0D;
    StatusPacket status_packet(CURRENT_TICK, BATTERY_VOLTAGE, TOTAL_CURRENT, MOTOR_CURRENT);
    status_packet.version_ID = VERSION_ID;
    // Little endian on the wire, i.e. LSB goes first
    uint8_t expected[] = {
        0x50, // id
        0x01, 0x02, 0x03, 0x04, // tick
        0x05, 0x06, 0x07, 0x08, // version ID
        0x09, 0x0A, // battery voltage
        0x0B, 0x0C, // total current
        0x0D, 0x0E, // motor current
        0x5F // CRC: XOR of all the bytes above
    };

    SimulatedUART sim_uart;
    RobotPrinter printer(sim_uart);

    printer.print(status_packet);

    uint8_t actual[sizeof(expected)];
    for (unsigned i = 0; i < sizeof(expected); i++) {
        actual[i] = sim_uart.read();
    }

    zassert_mem_equal(actual, expected, sizeof(expected));
}

ZTEST(robot_packets, test_sonar_packet)
{
    const int PACKET_ID = 101;
    // Every byte differs, so a swapped or misplaced byte shows.
    const uint32_t CURRENT_TICK = 0x11121314;
    const uint32_t MEASUREMENT = 0xdeadbeef;

    SonarPacket sonar_packet(PACKET_ID, CURRENT_TICK, MEASUREMENT);
    // Little endian on the wire, i.e. LSB goes first
    uint8_t expected[] = {
        0x65, // id
        0x14, 0x13, 0x12, 0x11, // tick
        0xEF, 0xBE, 0xAD, 0xDE, // measurement
        0x43 // CRC: XOR of all the bytes above
    };

    SimulatedUART sim_uart;
    RobotPrinter printer(sim_uart);

    printer.print(sonar_packet);

    uint8_t actual[sizeof(expected)];
    for (unsigned i = 0; i < sizeof(expected); i++) {
        actual[i] = sim_uart.read();
    }

    zassert_mem_equal(actual, expected, sizeof(expected));
}

ZTEST_SUITE(robot_packets, NULL, NULL, NULL, NULL, NULL);
