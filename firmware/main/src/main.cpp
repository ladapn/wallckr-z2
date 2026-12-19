#include "AutoSteering.h"
#include "Battery.h"
#include "ClosedLoopMotorController.h"
#include "ControlLoop.h"
#include "ExpFilter.h"
#include "ExternalCommandDecoder.h"
#include "Motion.h"
#include "OvladackaParser.h"
#include "Regulator.h"
#include "Robot.h"
#include "RobotPrinter.h"
#include "Sensing.h"
#include "ZephyrAnalogSensors.h"
#include "ZephyrMotorController.h"
#include "ZephyrNusStream.h"
#include "ZephyrRobotIndicators.h"
#include "ZephyrSteeringServo.h"
#include "ZephyrUltrasonicSensor.h"
#include "ZephyrWheelEncoder.h"

#include <etl/array.h>
#include <zephyr/app_version.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(wallckr, LOG_LEVEL_INF);

namespace {

// The control loop's tick (v1's 100 ms automatic action; ControlLoop runs
// the status check on every 10th, and the motor speed loop on every one).
constexpr k_timeout_t TICK_PERIOD = K_MSEC(ControlLoop::TICK_PERIOD_MS);

// A hung control thread resets the MCU after this long without a tick; the
// reset re-runs init, which stops the motor first. Several ticks, so a slow
// tick (three out-of-range sensors plus a status check) never trips it. The
// IWDG runs from the LSI (17-47 kHz on the F401, 32 kHz nominal), so the real
// timeout is anywhere from ~340 to ~940 ms.
constexpr uint32_t WATCHDOG_TIMEOUT_MS = 500;

// v1's NewPing maximum; a timeout reads as this distance.
constexpr unsigned int MAX_DISTANCE_CM = 200;

// Battery thresholds in mV at the ADC pin, behind the 1/5 divider.
constexpr int BATTERY_CELL_COUNT = 8;
constexpr int BATTERY_VOLTAGE_DIVIDER_FACTOR = 5;
constexpr uint16_t BATTERY_CELL_CUTOFF_mVDC = 900;
constexpr uint16_t BATTERY_PACK_CUTOFF_mVDC
    = BATTERY_CELL_CUTOFF_mVDC * BATTERY_CELL_COUNT / BATTERY_VOLTAGE_DIVIDER_FACTOR;
// v1's 50 mV behind its 1/16 divider: 800 mV at the pack.
constexpr uint16_t BATTERY_HYSTERESIS_mVDC = 160;

// Wall-following steering, as in v1.
constexpr int FILTER_N = 4;
constexpr int K_GAIN = 5;
constexpr int RIGHT_DISTANCE_SETPOINT_CM = 25;
constexpr int INSENSITIV_CM = 2;
constexpr int REGULATOR_ACTION_LIMIT_UP = 45;
constexpr int REGULATOR_ACTION_LIMIT_BOTTOM = -30;

// Motor speed loop. UNTUNED PLACEHOLDERS, to be replaced from the step test
// (docs/MOTOR_CONTROL_PLAN.md, step 6). V_MAX is about half the GM37's rated
// 300 rpm at the main shaft (rated unloaded at its nominal voltage; the
// battery gives less), so ovladacka's full speed stays reachable. The gains
// are lambda tuning (Kp = tau / (K * lambda), Ki = 1 / (K * lambda)) on
// guesses: K = 7.5 counts/s per duty (300 rpm, 1,900 counts/s, at full duty),
// tau = 50 ms, lambda = 300 ms.
constexpr float V_MAX_COUNTS_PER_S = 1000.0F;
constexpr float SPEED_KP = 0.022F;
constexpr float SPEED_KI = 0.44F;
// Whether the encoder counts down when driving forward. UNCHECKED: set it from
// bring-up's motor step before driving (see "Drivetrain" in
// docs/DESIGN_NOTES.md). If it is wrong, the loop sees the wheel turning
// backwards and runs the motor at full duty.
constexpr bool ENCODER_REVERSED = false;

#define MOTOR_NODE DT_NODELABEL(motor)
#define ENCODER_NODE DT_NODELABEL(encoder)

// The STM32 qdec driver counts from 0 up to the largest multiple of
// counts-per-revolution below TIM4's 16-bit limit, then wraps (its auto-reload
// value, set in qdec_stm32_initialize(), is this minus one).
constexpr int32_t ENCODER_COUNTER_MODULUS
    = UINT16_MAX - UINT16_MAX % DT_PROP(ENCODER_NODE, st_counts_per_revolution);
#define SERVO_NODE DT_NODELABEL(steering_servo)
#define CURRENT_NODE DT_NODELABEL(supply_current)

k_event control_events;
k_timer tick_timer;

void on_tick(k_timer*)
{
    k_event_post(&control_events, ControlLoop::TICK_EVENT);
}

const device* const watchdog = DEVICE_DT_GET(DT_NODELABEL(iwdg));

// Start the watchdog; it can't be stopped again. channel is what wdt_feed()
// takes.
int start_watchdog(int& channel)
{
    if (!device_is_ready(watchdog)) {
        return -ENODEV;
    }
    const wdt_timeout_cfg config {
        .window = { .min = 0, .max = WATCHDOG_TIMEOUT_MS },
        .callback = nullptr,
        .flags = WDT_FLAG_RESET_SOC,
    };
    channel = wdt_install_timeout(watchdog, &config);
    if (channel < 0) {
        return channel;
    }
    // Paused while a debugger halts the core, so stepping doesn't reset it.
    // The STM32 driver starts the IWDG before it can time out waiting for
    // the register update (-ENODEV), so that failure resets the MCU anyway.
    return wdt_setup(watchdog, WDT_OPT_PAUSE_HALTED_BY_DBG);
}

bool init_ok(int ret, const char* what)
{
    if (ret) {
        LOG_ERR("%s init failed: %d", what, ret);
    }
    return ret == 0;
}

} // namespace

// The main thread is the control thread: it owns the robot, and nothing else
// calls into it. The objects live on its stack, as in v1's loop(); main()
// never returns once they exist.
int main()
{
    LOG_INF("wallckr-z2 %s", APP_VERSION_EXTENDED_STRING);

    k_event_init(&control_events);
    k_timer_init(&tick_timer, on_tick, nullptr);

    // Front = J4 (Sensor 3), right front = J3 (Sensor 2), right = J2
    // (Sensor 1, v1's right center).
    ZephyrUltrasonicSensor sonar_front(GPIO_DT_SPEC_GET(DT_NODELABEL(ultrasonic3), trigger_gpios),
        GPIO_DT_SPEC_GET(DT_NODELABEL(ultrasonic3), echo_gpios), MAX_DISTANCE_CM);
    ZephyrUltrasonicSensor sonar_right_front(GPIO_DT_SPEC_GET(DT_NODELABEL(ultrasonic2), trigger_gpios),
        GPIO_DT_SPEC_GET(DT_NODELABEL(ultrasonic2), echo_gpios), MAX_DISTANCE_CM);
    ZephyrUltrasonicSensor sonar_right_center(GPIO_DT_SPEC_GET(DT_NODELABEL(ultrasonic1), trigger_gpios),
        GPIO_DT_SPEC_GET(DT_NODELABEL(ultrasonic1), echo_gpios), MAX_DISTANCE_CM);
    ZephyrBatterySensor battery_sensor(ADC_DT_SPEC_GET(DT_NODELABEL(battery_voltage)));
    ZephyrCurrentSensor current_sensor(ADC_DT_SPEC_GET(CURRENT_NODE),
        DT_PROP(CURRENT_NODE, sense_resistor_milli_ohms), DT_PROP(CURRENT_NODE, sense_gain_mult),
        DT_PROP(CURRENT_NODE, sense_gain_div));
    ZephyrMotorController motor_controller(PWM_DT_SPEC_GET(MOTOR_NODE), GPIO_DT_SPEC_GET(MOTOR_NODE, ph_gpios));
    ZephyrWheelEncoder wheel_encoder(DEVICE_DT_GET(ENCODER_NODE), ENCODER_COUNTER_MODULUS, ENCODER_REVERSED);
    ZephyrSteeringServo steering_servo(
        PWM_DT_SPEC_GET(SERVO_NODE), DT_PROP(SERVO_NODE, min_pulse), DT_PROP(SERVO_NODE, max_pulse));
    ZephyrRobotIndicators robot_indicators(GPIO_DT_SPEC_GET(DT_NODELABEL(led_state1), gpios),
        GPIO_DT_SPEC_GET(DT_NODELABEL(led_state2), gpios), GPIO_DT_SPEC_GET(DT_NODELABEL(led_err), gpios));
    ZephyrNusStream nus_stream(control_events, ControlLoop::COMMAND_EVENT, ControlLoop::LINK_LOST_EVENT);

    // The motor first, so it is stopped as early as possible, then the LEDs,
    // so that any failure, the motor's included, can be shown on LED_ERR.
    int watchdog_channel = 0;
    bool motor_ok = init_ok(motor_controller.init(), "motor");
    bool leds_ok = init_ok(robot_indicators.init(), "LEDs");
    if (!motor_ok || !leds_ok || !init_ok(steering_servo.init(), "servo")
        || !init_ok(wheel_encoder.init(), "encoder") || !init_ok(sonar_front.init(), "front sensor") || !init_ok(sonar_right_front.init(), "right front sensor")
        || !init_ok(sonar_right_center.init(), "right sensor") || !init_ok(battery_sensor.init(), "battery sensor")
        || !init_ok(current_sensor.init(), "current sensor") || !init_ok(nus_stream.init(), "Bluetooth")
        // Last, so a failure above leaves the robot showing LED_ERR rather
        // than resetting over and over.
        || !init_ok(start_watchdog(watchdog_channel), "watchdog")) {
        // Without a serial console, a steady LED_ERR is the only sign.
        if (leds_ok) {
            robot_indicators.indicate_init_failure();
        }
        // Don't run the robot, but keep the objects alive: callbacks already
        // registered (echo interrupts, Bluetooth) still point at them.
        k_sleep(K_FOREVER);
    }

    RobotPrinter ble_out(nus_stream);
    DistanceSensors distance_sensors
        = { .front = sonar_front, .right_front = sonar_right_front, .right_center = sonar_right_center };
    Sensing robot_sensing(distance_sensors, ble_out);
    Battery robot_battery(
        battery_sensor, current_sensor, ble_out, BATTERY_PACK_CUTOFF_mVDC, BATTERY_HYSTERESIS_mVDC);
    ClosedLoopMotorController speed_loop(motor_controller, wheel_encoder, SPEED_KP, SPEED_KI,
        ControlLoop::TICK_PERIOD_MS, V_MAX_COUNTS_PER_S);
    Motion robot_motion(speed_loop, steering_servo);
    OvladackaParser ovladacka_parser;
    etl::array<InputStreamParser*, 1> command_parsers { &ovladacka_parser };
    ExternalCommandDecoder external_command_decoder(nus_stream, command_parsers);
    ExpFilter<int, FILTER_N> servo_cmd_filter;
    Regulator_P<int> side_distance_regulator(K_GAIN, RIGHT_DISTANCE_SETPOINT_CM, INSENSITIV_CM,
        REGULATOR_ACTION_LIMIT_UP, REGULATOR_ACTION_LIMIT_BOTTOM);
    AutoSteering<int> wall_following_steering(RIGHT_DISTANCE_SETPOINT_CM, side_distance_regulator, servo_cmd_filter);
    Robot robot(robot_sensing, robot_battery, robot_motion, wall_following_steering, external_command_decoder,
        robot_indicators);

    // First tick right away, so the first status check runs at boot as in v1.
    k_timer_start(&tick_timer, K_NO_WAIT, TICK_PERIOD);

    ControlLoop control_loop(robot, nus_stream, speed_loop);

    for (;;) {
        // Clears the events it returns atomically, so none posted meanwhile
        // is lost.
        uint32_t events = k_event_wait_safe(&control_events, ControlLoop::ALL_EVENTS, false, K_FOREVER);

        if (events & ControlLoop::TICK_EVENT) {
            wdt_feed(watchdog, watchdog_channel);
        }
        control_loop.on_wake(events, k_uptime_get_32());
        nus_stream.flush();
    }
}
