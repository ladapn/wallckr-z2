#include "Battery.h"
#include "RobotPackets.h"
#include "RobotPrinter.h"
#include "Sensing.h"
#include "simulated_uart.h"

#include <etl/array.h>
#include <zephyr/ztest.h>

namespace {

class StubDistanceSensor : public IDistanceSensor {
public:
    unsigned long distance_cm;

    explicit StubDistanceSensor(unsigned long cm)
        : distance_cm(cm)
    {
    }

    bool trigger_measurement() override { return true; }
    unsigned long get_distance_raw_cm() override { return distance_cm; }
    unsigned long get_distance_filtered_cm() override { return distance_cm; }
};

class StubBatterySensor : public IBatterySensor {
public:
    uint16_t voltage_mVDC = 0;
    uint16_t get_battery_voltage_adc() override { return 0; }
    uint16_t get_battery_voltage_mVDC() override { return voltage_mVDC; }
};

class StubCurrentSensor : public ICurrentSensor {
public:
    uint16_t current_mA = 0;
    uint16_t get_current_mA() override { return current_mA; }
};

// Packet lengths by ID, as ovladacka's packet_definition.json gives them:
// ultrasound (100 to 103) is <BIIB, status (80) is <BIIHHHB.
constexpr size_t ULTRASOUND_LENGTH = 10;
constexpr size_t STATUS_LENGTH = 16;

size_t packet_length(uint8_t id)
{
    if (id >= FRONT_US_ID && id <= RIGHT_BACK_US_ID) {
        return ULTRASOUND_LENGTH;
    }
    if (id == STATUS_ID) {
        return STATUS_LENGTH;
    }
    return 0;
}

/**
 * One packet read off the stream the way ovladacka does: the ID byte gives
 * the length, the rest follows, and the last byte is the XOR of the others.
 */
class Packet {
    etl::array<uint8_t, STATUS_LENGTH> bytes { };

public:
    size_t length = 0;

    explicit Packet(SimulatedUART& stream)
    {
        bytes[0] = static_cast<uint8_t>(stream.read());
        length = packet_length(bytes[0]);
        zassert_not_equal(length, 0, "unknown packet ID %u", bytes[0]);
        zassert_true(stream.available() >= static_cast<int>(length - 1), "packet %u cut short", bytes[0]);
        for (size_t i = 1; i < length; i++) {
            bytes[i] = static_cast<uint8_t>(stream.read());
        }

        uint8_t crc = 0;
        for (size_t i = 0; i + 1 < length; i++) {
            crc ^= bytes[i];
        }
        zassert_equal(bytes[length - 1], crc, "bad CRC in packet %u", bytes[0]);
    }

    uint8_t id() const { return bytes[0]; }

    uint16_t uint16_at(size_t offset) const
    {
        return static_cast<uint16_t>(bytes[offset] | bytes[offset + 1] << 8);
    }

    uint32_t uint32_at(size_t offset) const
    {
        return uint16_at(offset) | static_cast<uint32_t>(uint16_at(offset + 2)) << 16;
    }
};

void assert_sonar_packet(SimulatedUART& stream, uint8_t id, uint32_t tick, uint32_t distance_cm)
{
    Packet packet(stream);
    zassert_equal(packet.id(), id);
    zassert_equal(packet.length, ULTRASOUND_LENGTH);
    zassert_equal(packet.uint32_at(1), tick, "packet %u", id);
    zassert_equal(packet.uint32_at(5), distance_cm, "packet %u", id);
}

} // namespace

// What a status-check tick sends, read back as ovladacka would. Battery and
// Sensing share one stream, and the status check runs before the automatic
// action, as firmware/main's control loop does; this test sets both up itself,
// so it checks what they send, not main's wiring.
ZTEST(telemetry_stream, test_status_check_tick)
{
    const uint32_t TICK_MS = 4200;
    const uint16_t BATTERY_mVDC = 1234;
    const uint16_t CURRENT_mA = 567;
    const unsigned long FRONT_CM = 123;
    const unsigned long RIGHT_FRONT_CM = 45;
    const unsigned long RIGHT_CENTER_CM = 67;

    SimulatedUART stream;
    RobotPrinter printer(stream);

    StubBatterySensor battery_sensor;
    battery_sensor.voltage_mVDC = BATTERY_mVDC;
    StubCurrentSensor current_sensor;
    current_sensor.current_mA = CURRENT_mA;
    Battery battery(battery_sensor, current_sensor, printer, 1000, 100);

    StubDistanceSensor front(FRONT_CM);
    StubDistanceSensor right_front(RIGHT_FRONT_CM);
    StubDistanceSensor right_center(RIGHT_CENTER_CM);
    DistanceSensors sensors { front, right_front, right_center };
    Sensing sensing(sensors, printer);

    battery.is_ok(TICK_MS);
    DistanceMeasurements measurements;
    sensing.get_distance_measurements(TICK_MS, measurements);

    Packet status(stream);
    zassert_equal(status.id(), STATUS_ID);
    zassert_equal(status.length, STATUS_LENGTH);
    zassert_equal(status.uint32_at(1), TICK_MS);
    zassert_equal(status.uint32_at(5), WALLCKR_VERSION);
    zassert_equal(status.uint16_at(9), BATTERY_mVDC);
    zassert_equal(status.uint16_at(11), CURRENT_mA);
    // No motor current sensor: an implausibly high value means "not measured".
    zassert_equal(status.uint16_at(13), 0xFFFF);

    assert_sonar_packet(stream, FRONT_US_ID, TICK_MS, FRONT_CM);
    assert_sonar_packet(stream, RIGHT_FRONT_US_ID, TICK_MS, RIGHT_FRONT_CM);
    assert_sonar_packet(stream, RIGHT_CENTER_US_ID, TICK_MS, RIGHT_CENTER_CM);

    zassert_equal(stream.available(), 0, "unexpected bytes after the last packet");
}

ZTEST_SUITE(telemetry_stream, NULL, NULL, NULL, NULL, NULL);
