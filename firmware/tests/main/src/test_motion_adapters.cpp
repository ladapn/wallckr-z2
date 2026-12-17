#include "ZephyrMotorController.h"
#include "ZephyrSteeringServo.h"

#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/pwm/pwm_fake.h>
#include <zephyr/ztest.h>

// The fake PWM's calls are reset before every test by its own ztest rule;
// the binary defines fff's shared state once, here.
DEFINE_FFF_GLOBALS;

namespace {

#define MOTOR_NODE DT_NODELABEL(motor)
#define SERVO_NODE DT_NODELABEL(steering_servo)

const pwm_dt_spec motor_pwm = PWM_DT_SPEC_GET(MOTOR_NODE);
const gpio_dt_spec motor_ph = GPIO_DT_SPEC_GET(MOTOR_NODE, ph_gpios);
const pwm_dt_spec servo_pwm = PWM_DT_SPEC_GET(SERVO_NODE);

// The fake PWMs count at 1 GHz, so cycles are nanoseconds.
constexpr uint32_t MOTOR_PERIOD_NS = 40000;
constexpr uint32_t SERVO_PERIOD_NS = 20000000;

ZephyrMotorController make_motor()
{
    return ZephyrMotorController(motor_pwm, motor_ph);
}

ZephyrSteeringServo make_servo()
{
    return ZephyrSteeringServo(servo_pwm, DT_PROP(SERVO_NODE, min_pulse), DT_PROP(SERVO_NODE, max_pulse));
}

int ph()
{
    return gpio_emul_output_get(motor_ph.port, motor_ph.pin);
}

// The last PWM call went to this channel, with this period and pulse.
void assert_last_pulse(const pwm_dt_spec& pwm, uint32_t period_ns, uint32_t pulse_ns)
{
    zassert_true(fake_pwm_set_cycles_fake.call_count > 0, "no PWM call");
    zassert_equal_ptr(fake_pwm_set_cycles_fake.arg0_val, pwm.dev);
    zassert_equal(fake_pwm_set_cycles_fake.arg1_val, pwm.channel);
    zassert_equal(fake_pwm_set_cycles_fake.arg2_val, period_ns);
    zassert_equal(fake_pwm_set_cycles_fake.arg3_val, pulse_ns, "pulse %u ns, expected %u",
        fake_pwm_set_cycles_fake.arg3_val, pulse_ns);
    zassert_equal(fake_pwm_set_cycles_fake.arg4_val, pwm.flags);
}

} // namespace

ZTEST(motion_adapters, test_motor_init_stops_with_ph_low)
{
    ZephyrMotorController motor = make_motor();
    zassert_ok(motor.init());

    gpio_flags_t flags = 0;
    zassert_ok(gpio_emul_flags_get(motor_ph.port, motor_ph.pin, &flags));
    zassert_true(flags & GPIO_OUTPUT);
    zassert_equal(ph(), 0);
    zassert_equal(fake_pwm_set_cycles_fake.call_count, 1);
    assert_last_pulse(motor_pwm, MOTOR_PERIOD_NS, 0);
}

ZTEST(motion_adapters, test_motor_duty_is_speed_over_255)
{
    ZephyrMotorController motor = make_motor();
    zassert_ok(motor.init());

    // Same duty as v1's analogWrite(speed), at 25 kHz.
    zassert_true(motor.set_speed(255));
    assert_last_pulse(motor_pwm, MOTOR_PERIOD_NS, MOTOR_PERIOD_NS);
    zassert_equal(ph(), 1);

    // 40000 * 128 / 255 = 20078.4, truncated.
    zassert_true(motor.set_speed(128));
    assert_last_pulse(motor_pwm, MOTOR_PERIOD_NS, 20078);

    zassert_true(motor.set_speed(1));
    assert_last_pulse(motor_pwm, MOTOR_PERIOD_NS, 156);

    zassert_true(motor.set_speed(0));
    assert_last_pulse(motor_pwm, MOTOR_PERIOD_NS, 0);
}

ZTEST(motion_adapters, test_motor_ph_sets_direction)
{
    ZephyrMotorController motor = make_motor();
    zassert_ok(motor.init());

    // Reverse: PH inactive, duty from the magnitude.
    zassert_true(motor.set_speed(-100));
    zassert_equal(ph(), 0);
    assert_last_pulse(motor_pwm, MOTOR_PERIOD_NS, 15686);

    zassert_true(motor.set_speed(-255));
    assert_last_pulse(motor_pwm, MOTOR_PERIOD_NS, MOTOR_PERIOD_NS);

    // Zero counts as forward.
    zassert_true(motor.set_speed(0));
    zassert_equal(ph(), 1);

    zassert_true(motor.set_speed(100));
    zassert_equal(ph(), 1);
    assert_last_pulse(motor_pwm, MOTOR_PERIOD_NS, 15686);
}

ZTEST(motion_adapters, test_motor_rejects_out_of_range_speed)
{
    ZephyrMotorController motor = make_motor();
    zassert_ok(motor.init());
    zassert_true(motor.set_speed(-50));
    unsigned int calls = fake_pwm_set_cycles_fake.call_count;

    // Neither the duty nor the direction changes.
    zassert_false(motor.set_speed(256));
    zassert_false(motor.set_speed(-256));
    zassert_false(motor.set_speed(1000));
    zassert_equal(fake_pwm_set_cycles_fake.call_count, calls);
    zassert_equal(ph(), 0);
    assert_last_pulse(motor_pwm, MOTOR_PERIOD_NS, 7843);
}

ZTEST(motion_adapters, test_motor_stop_keeps_direction)
{
    ZephyrMotorController motor = make_motor();
    zassert_ok(motor.init());

    // As in v1, stopping only drops the duty to 0.
    zassert_true(motor.set_speed(-200));
    motor.stop();
    assert_last_pulse(motor_pwm, MOTOR_PERIOD_NS, 0);
    zassert_equal(ph(), 0);
}

ZTEST(motion_adapters, test_motor_reports_pwm_failure)
{
    ZephyrMotorController motor = make_motor();
    zassert_ok(motor.init());

    fake_pwm_set_cycles_fake.return_val = -EIO;
    zassert_false(motor.set_speed(100));
}

ZTEST(motion_adapters, test_servo_init_centres_at_1500_us)
{
    ZephyrSteeringServo servo = make_servo();
    zassert_ok(servo.init());

    // Where the Arduino Servo library holds it until the first write.
    zassert_equal(fake_pwm_set_cycles_fake.call_count, 1);
    assert_last_pulse(servo_pwm, SERVO_PERIOD_NS, 1500000);
}

ZTEST(motion_adapters, test_servo_maps_angle_onto_pulse_range)
{
    ZephyrSteeringServo servo = make_servo();
    zassert_ok(servo.init());

    // 0-180 degrees onto 544-2400 us, linearly, truncated to the ns.
    zassert_true(servo.set_angle(0));
    assert_last_pulse(servo_pwm, SERVO_PERIOD_NS, 544000);

    zassert_true(servo.set_angle(180));
    assert_last_pulse(servo_pwm, SERVO_PERIOD_NS, 2400000);

    zassert_true(servo.set_angle(90));
    assert_last_pulse(servo_pwm, SERVO_PERIOD_NS, 1472000);

    // SERVO_CENTER: 544000 + 1856000 * 80 / 180 = 1368888.9 ns.
    zassert_true(servo.set_angle(80));
    assert_last_pulse(servo_pwm, SERVO_PERIOD_NS, 1368888);
}

ZTEST(motion_adapters, test_servo_clamps_angle)
{
    ZephyrSteeringServo servo = make_servo();
    zassert_ok(servo.init());

    // As Arduino's Servo::write() does.
    zassert_true(servo.set_angle(-10));
    assert_last_pulse(servo_pwm, SERVO_PERIOD_NS, 544000);

    zassert_true(servo.set_angle(200));
    assert_last_pulse(servo_pwm, SERVO_PERIOD_NS, 2400000);
}

ZTEST(motion_adapters, test_servo_init_reports_pwm_failure)
{
    ZephyrSteeringServo servo = make_servo();

    fake_pwm_set_cycles_fake.return_val = -EIO;
    zassert_equal(servo.init(), -EIO);
}

ZTEST(motion_adapters, test_servo_reports_pwm_failure)
{
    ZephyrSteeringServo servo = make_servo();
    zassert_ok(servo.init());

    fake_pwm_set_cycles_fake.return_val = -EIO;
    zassert_false(servo.set_angle(90));
}

ZTEST_SUITE(motion_adapters, nullptr, nullptr, nullptr, nullptr, nullptr);
