#include "ClosedLoopMotorController.h"
#include "ControlLoop.h"
#include "MotionConstants.h"
#include "OvladackaParser.h"
#include "Robot.h"
#include "RobotPackets.h"
#include "RobotPrinter.h"
#include "simulated_uart.h"

#include <string.h>
#include <zephyr/ztest.h>

namespace {

// What the robot did during a wake, one letter per call, in order:
// e = wheel encoder read (motor speed loop), r = command byte read,
// b = battery read (status check), s = distance sensor read (automatic
// action), m = motor speed set.
char call_log[128];
size_t call_log_len;

void log_call(char call)
{
    if (call_log_len < sizeof(call_log) - 1) {
        call_log[call_log_len++] = call;
        call_log[call_log_len] = '\0';
    }
}

void clear_call_log()
{
    call_log_len = 0;
    call_log[0] = '\0';
}

class LoggingDistanceSensor : public IDistanceSensor {
public:
    int reads = 0;

    bool trigger_measurement() override { return true; }
    unsigned long get_distance_raw_cm() override { return read(); }
    unsigned long get_distance_filtered_cm() override { return read(); }

private:
    unsigned long read()
    {
        reads++;
        log_call('s');
        return 100;
    }
};

class LoggingBatterySensor : public IBatterySensor {
public:
    int reads = 0;

    uint16_t get_battery_voltage_adc() override { return 0; }
    uint16_t get_battery_voltage_mVDC() override
    {
        reads++;
        log_call('b');
        return 8000;
    }
};

class StubCurrentSensor : public ICurrentSensor {
public:
    uint16_t get_current_mA() override { return 0; }
};

class LoggingMotorController : public IMotorController {
public:
    int last_speed = 0;
    int set_speed_calls = 0;

    bool set_speed(int speed) override
    {
        last_speed = speed;
        set_speed_calls++;
        log_call('m');
        return true;
    }
    void stop() override { }
};

class LoggingWheelEncoder : public IWheelEncoder {
public:
    int reads = 0;

    bool read_counts(int32_t& counts) override
    {
        reads++;
        log_call('e');
        counts = 0;
        return true;
    }
};

class StubMotorController : public IMotorController {
public:
    bool set_speed(int) override { return true; }
    void stop() override { }
};

class StubSteeringServo : public ISteeringServo {
public:
    bool set_angle(int) override { return true; }
};

class StubRobotIndicators : public IRobotIndicators {
public:
    int indicate_robot_state(RobotIndicatorState) override { return 0; }
    int indicate_battery_warning() override { return 0; }
};

// The command stream: plays back a script once, or, endless, cycles through
// it and never runs dry, like bytes that keep arriving while the control
// thread drains them.
class ScriptedStream : public IRobotIOStream {
public:
    // An endless stream gives up after this many reads, so a drain that
    // doesn't stop fails its test instead of hanging the suite.
    static constexpr int ENDLESS_READ_LIMIT = 300;

    int reads = 0;

    void play(const char* script, bool endless = false)
    {
        data = script;
        len = strlen(script);
        pos = 0;
        this->endless = endless;
    }

    int available() override
    {
        if (endless) {
            return reads < ENDLESS_READ_LIMIT ? static_cast<int>(len) : 0;
        }
        return static_cast<int>(len - pos);
    }

    int read() override
    {
        if (!endless && pos == len) {
            return -1;
        }
        reads++;
        log_call('r');
        int c = static_cast<uint8_t>(data[pos++]);
        if (endless && pos == len) {
            pos = 0;
        }
        return c;
    }

    size_t write(uint8_t) override { return 1; }
    size_t write(etl::span<const uint8_t> bytes) override { return bytes.size(); }

private:
    const char* data = "";
    size_t len = 0;
    size_t pos = 0;
    bool endless = false;
};

class IdentityRegulator : public Regulator<int> {
protected:
    int regulator_equation(int e) override { return e; }

public:
    IdentityRegulator()
        : Regulator<int>(1, 0, 0, 45, -30)
    {
    }
};

class IdentityFilter : public IFilter<int> {
public:
    int next(int input) override { return input; }
};

const int SIDE_DISTANCE_SETPOINT_CM = 25;
const uint16_t BATTERY_CUTOFF_mVDC = 450;
const uint16_t BATTERY_HYSTERESIS_mVDC = 50;

constexpr uint32_t TICK = ControlLoop::TICK_EVENT;
constexpr uint32_t COMMAND = ControlLoop::COMMAND_EVENT;
constexpr uint32_t LINK_LOST = ControlLoop::LINK_LOST_EVENT;

// A whole robot around the control loop, built from the stand-ins above.
struct Rig {
    LoggingDistanceSensor front_sensor, right_front_sensor, right_center_sensor;
    DistanceSensors distance_sensors { front_sensor, right_front_sensor, right_center_sensor };
    SimulatedUART sensing_stream;
    RobotPrinter sensing_printer { sensing_stream };
    Sensing robot_sensing { distance_sensors, sensing_printer };

    LoggingBatterySensor battery_sensor;
    StubCurrentSensor current_sensor;
    SimulatedUART battery_stream;
    RobotPrinter battery_printer { battery_stream };
    Battery robot_battery { battery_sensor, current_sensor, battery_printer, BATTERY_CUTOFF_mVDC,
        BATTERY_HYSTERESIS_mVDC };

    LoggingMotorController motor;
    StubSteeringServo servo;
    Motion robot_motion { motor, servo };

    IdentityRegulator regulator;
    IdentityFilter filter;
    AutoSteering<int> wall_following_steering { SIDE_DISTANCE_SETPOINT_CM, regulator, filter };

    ScriptedStream command_stream;
    OvladackaParser command_parser;
    InputStreamParser* parsers[1] { &command_parser };
    ExternalCommandDecoder external_command_decoder { command_stream, parsers };

    StubRobotIndicators indicators;

    Robot robot { robot_sensing, robot_battery, robot_motion, wall_following_steering, external_command_decoder,
        indicators };

    // The speed loop only shows when ControlLoop reads its encoder: Motion
    // drives the logging motor above directly, so the existing checks of
    // the commanded speed stay as they are.
    LoggingWheelEncoder wheel_encoder;
    StubMotorController loop_motor;
    ClosedLoopMotorController speed_loop { loop_motor, wheel_encoder, 0.1F, 0.0F, ControlLoop::TICK_PERIOD_MS,
        1000.0F };

    ControlLoop control_loop { robot, command_stream, speed_loop };
};

// The ID and time stamp of the next packet on a telemetry stream (both
// packet kinds start with the ID byte, then the time, little-endian).
void assert_packet_time(SimulatedUART& stream, uint8_t id, uint32_t time_ms)
{
    zassert_equal(stream.read(), id);
    uint32_t stamp = 0;
    for (int shift = 0; shift < 32; shift += 8) {
        stamp |= static_cast<uint32_t>(stream.read()) << shift;
    }
    zassert_equal(stamp, time_ms, "packet %u", id);
}

void before_each(void*)
{
    clear_call_log();
}

} // namespace

ZTEST(control_loop, test_status_check_on_every_tenth_tick_from_the_first)
{
    Rig rig;

    for (uint32_t tick = 0; tick < 25; tick++) {
        int reads_before = rig.battery_sensor.reads;
        rig.control_loop.on_wake(TICK, tick * 100);

        int expected = tick % ControlLoop::STATUS_CHECK_TICKS == 0 ? 1 : 0;
        zassert_equal(rig.battery_sensor.reads - reads_before, expected, "tick %u", tick);
    }
    // The automatic action runs on every tick.
    zassert_equal(rig.front_sensor.reads, 25);
}

ZTEST(control_loop, test_only_ticks_count_towards_the_status_check)
{
    Rig rig;

    rig.control_loop.on_wake(TICK, 0);
    // Not a multiple of 10 wakes, so counting them would shift the checks.
    for (int wake = 0; wake < 7; wake++) {
        rig.control_loop.on_wake(COMMAND, 0);
        rig.control_loop.on_wake(LINK_LOST, 0);
    }
    zassert_equal(rig.battery_sensor.reads, 1);

    // Ticks 1 to 9 skip it, tick 10 runs it.
    for (int tick = 1; tick < 10; tick++) {
        rig.control_loop.on_wake(TICK, 0);
    }
    zassert_equal(rig.battery_sensor.reads, 1);
    rig.control_loop.on_wake(TICK, 0);
    zassert_equal(rig.battery_sensor.reads, 2);
}

ZTEST(control_loop, test_tick_passes_the_time_on)
{
    Rig rig;

    rig.control_loop.on_wake(TICK, 1234);

    assert_packet_time(rig.battery_stream, STATUS_ID, 1234);
    assert_packet_time(rig.sensing_stream, FRONT_US_ID, 1234);
}

ZTEST(control_loop, test_command_applies_at_once_without_automatic_action)
{
    Rig rig;
    rig.command_stream.play(":a!"); // UP

    rig.control_loop.on_wake(COMMAND, 0);

    zassert_equal(rig.motor.last_speed, SPEED_INCREMENT);
    zassert_str_equal(call_log, "rrrm");
}

ZTEST(control_loop, test_all_queued_commands_apply_in_one_wake)
{
    Rig rig;
    rig.command_stream.play(":a!:a!:a!");

    rig.control_loop.on_wake(COMMAND, 0);

    zassert_equal(rig.motor.last_speed, 3 * SPEED_INCREMENT);
    zassert_equal(rig.command_stream.available(), 0);
    zassert_equal(rig.motor.set_speed_calls, 1, "applied once, after the drain");
}

ZTEST(control_loop, test_drain_ends_while_bytes_keep_arriving)
{
    Rig rig;
    rig.command_stream.play(":a!", true);

    rig.control_loop.on_wake(COMMAND, 0);

    // As many decoder calls as there were bytes when the wake started: three
    // calls, each reading one whole UP; the rest waits for the next wake.
    zassert_equal(rig.command_stream.reads, 9);
    zassert_equal(rig.motor.last_speed, 3 * SPEED_INCREMENT);
}

ZTEST(control_loop, test_link_lost_stops_after_the_commands_of_the_same_wake)
{
    Rig rig;
    rig.command_stream.play(":a!:a!");

    rig.control_loop.on_wake(COMMAND | LINK_LOST, 0);

    zassert_equal(rig.command_stream.available(), 0, "commands still read");
    // The motor never sees the commands' speed (Motion skips writing the
    // speed it already has, 0).
    zassert_equal(rig.motor.set_speed_calls, 0);
}

ZTEST(control_loop, test_link_lost_alone_stops_the_motor)
{
    Rig rig;
    rig.command_stream.play(":a!");
    rig.control_loop.on_wake(COMMAND, 0);
    zassert_equal(rig.motor.last_speed, SPEED_INCREMENT);
    clear_call_log();

    rig.control_loop.on_wake(LINK_LOST, 0);

    zassert_equal(rig.motor.last_speed, 0);
    zassert_str_equal(call_log, "m");
}

ZTEST(control_loop, test_tick_with_command_reads_commands_then_checks_then_drives)
{
    Rig rig;
    rig.command_stream.play(":a!");

    rig.control_loop.on_wake(TICK | COMMAND, 0);

    // Speed loop, commands, status check (first tick), automatic action
    // (front, right-front, right sensors), then the motor.
    zassert_str_equal(call_log, "errrbsssm");
    zassert_equal(rig.motor.last_speed, SPEED_INCREMENT);
}

ZTEST(control_loop, test_speed_loop_runs_first_on_every_tick_only)
{
    Rig rig;

    for (uint32_t tick = 0; tick < 12; tick++) {
        clear_call_log();
        rig.control_loop.on_wake(TICK, tick * 100);
        // Before the status check and the pings, whose length varies.
        zassert_equal(call_log[0], 'e', "tick %u: %s", tick, call_log);
    }
    zassert_equal(rig.wheel_encoder.reads, 12);

    rig.control_loop.on_wake(COMMAND, 0);
    rig.control_loop.on_wake(LINK_LOST, 0);
    zassert_equal(rig.wheel_encoder.reads, 12, "only ticks run the speed loop");
}

ZTEST(control_loop, test_every_wake_applies_the_motion_command)
{
    Rig rig;

    // Change the command behind the loop's back (the stream is empty again
    // when it wakes); Motion only writes a speed that changed.
    rig.command_stream.play(":a!");
    rig.robot.check_external_command();
    rig.control_loop.on_wake(TICK, 0);
    zassert_equal(rig.motor.last_speed, SPEED_INCREMENT);

    rig.command_stream.play(":a!");
    rig.robot.check_external_command();
    rig.control_loop.on_wake(COMMAND, 0);
    zassert_equal(rig.motor.last_speed, 2 * SPEED_INCREMENT);

    rig.control_loop.on_wake(LINK_LOST, 0);
    zassert_equal(rig.motor.last_speed, 0);
}

ZTEST_SUITE(control_loop, NULL, NULL, before_each, NULL, NULL);
