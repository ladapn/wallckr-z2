#include "ClosedLoopMotorController.h"

#include <zephyr/ztest.h>

namespace {

// Records the duty it was given, as the open-loop motor controller, or fails.
class FakeMotor : public IMotorController {
public:
    int speed = 0;
    int set_speed_calls = 0;
    int stop_calls = 0;
    bool fails = false;

    // A failed write leaves speed as it was, as the real driver might.
    bool set_speed(int new_speed) override
    {
        set_speed_calls++;
        if (fails) {
            return false;
        }
        speed = new_speed;
        return true;
    }
    void stop() override
    {
        speed = 0;
        stop_calls++;
    }
};

// Reports the same count every period, or a read failure.
class FakeEncoder : public IWheelEncoder {
public:
    int32_t counts_per_read = 0;
    bool fails = false;

    bool read_counts(int32_t& counts) override
    {
        if (fails) {
            return false;
        }
        counts = counts_per_read;
        return true;
    }
};

const int PERIOD_MS = 100;
const float MAX_COUNTS_PER_S = 2000.0f;
const float KP = 0.1f;

} // namespace

ZTEST(closed_loop_motor, test_rejects_speed_out_of_range)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, KP, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    zassert_false(controller.set_speed(256));
    zassert_false(controller.set_speed(-256));
    zassert_true(controller.set_speed(255));
    zassert_true(controller.set_speed(-255));
}

ZTEST(closed_loop_motor, test_duty_changes_only_on_update)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, KP, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    zassert_equal(motor.set_speed_calls, 0);

    controller.update();
    zassert_equal(motor.set_speed_calls, 1);
}

ZTEST(closed_loop_motor, test_proportional_duty_from_speed_error)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, KP, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    // Target 2000 counts/s; 100 counts per 100 ms is 1000 counts/s.
    controller.set_speed(255);
    encoder.counts_per_read = 100;
    controller.update();

    zassert_equal(motor.speed, 100); // 0.1 * (2000 - 1000)
}

ZTEST(closed_loop_motor, test_speed_is_a_fraction_of_max)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, KP, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(51); // 51 / 255 of 2000 = 400 counts/s
    controller.update();

    zassert_equal(motor.speed, 40);
}

ZTEST(closed_loop_motor, test_backward)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, KP, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(-255);
    encoder.counts_per_read = -100;
    controller.update();

    zassert_equal(motor.speed, -100);
}

ZTEST(closed_loop_motor, test_integral_raises_duty_while_too_slow)
{
    FakeMotor motor;
    FakeEncoder encoder;
    // 0.5 * 1000 counts/s * 0.1 s = 50 duty per period
    ClosedLoopMotorController controller(motor, encoder, 0.0f, 0.5f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    encoder.counts_per_read = 100;
    controller.update();
    zassert_equal(motor.speed, 50);
    controller.update();
    zassert_equal(motor.speed, 100);
}

ZTEST(closed_loop_motor, test_duty_is_clamped)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 1.0f, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    controller.update();
    zassert_equal(motor.speed, 255);

    controller.set_speed(-255);
    controller.update();
    zassert_equal(motor.speed, -255);
}

ZTEST(closed_loop_motor, test_zero_speed_stops_at_once_and_stays_stopped)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, KP, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    controller.update();
    controller.set_speed(0);
    zassert_equal(motor.stop_calls, 1);
    zassert_equal(motor.speed, 0);

    int calls = motor.set_speed_calls;
    encoder.counts_per_read = 50; // still coasting
    controller.update();
    zassert_equal(motor.set_speed_calls, calls, "the loop must not drive towards zero");
    zassert_equal(motor.speed, 0);
}

ZTEST(closed_loop_motor, test_stop_resets_target_and_integral)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 0.0f, 0.5f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    controller.update();
    controller.update(); // integral at 100
    controller.stop();
    zassert_equal(motor.speed, 0);

    controller.update();
    zassert_equal(motor.speed, 0, "stop() clears the target");

    controller.set_speed(255);
    controller.update();
    zassert_equal(motor.speed, 100, "integral restarts from zero"); // 0.5 * 2000 * 0.1
}

ZTEST(closed_loop_motor, test_encoder_failure_stops_motor_and_resets_integral)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 0.0f, 0.5f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    encoder.counts_per_read = 100;
    controller.update();
    controller.update(); // duty 100

    encoder.fails = true;
    controller.update();
    zassert_equal(motor.stop_calls, 1);
    zassert_equal(motor.speed, 0);

    // The target survives. The first good read covers two periods, so it only
    // resynchronises; the loop then restarts from zero integral.
    encoder.fails = false;
    encoder.counts_per_read = 200;
    controller.update();
    zassert_equal(motor.speed, 0);
    encoder.counts_per_read = 100;
    controller.update();
    zassert_equal(motor.speed, 50);
}

ZTEST(closed_loop_motor, test_failed_duty_write_stops_motor)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 0.0f, 0.5f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    encoder.counts_per_read = 100;
    controller.update();
    controller.update(); // duty 100

    motor.fails = true;
    controller.update();
    zassert_equal(motor.stop_calls, 1);
    zassert_equal(motor.speed, 0);

    // Encoder reads were fine, so no resync: the next period drives again,
    // from zero integral.
    motor.fails = false;
    controller.update();
    zassert_equal(motor.speed, 50);
}

ZTEST(closed_loop_motor, test_stop_before_first_update)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, KP, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.stop();
    zassert_equal(motor.stop_calls, 1);
    controller.update();
    zassert_equal(motor.set_speed_calls, 0);
}

// Runaway guard. With KP = 1, a 2000 counts/s target saturates the duty; the
// guard needs 500 ms of consecutive periods, so 5 periods of 100 ms.
const int RUNAWAY_PERIODS = 5;

ZTEST(closed_loop_motor, test_runaway_trips_after_five_periods)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 1.0f, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    encoder.counts_per_read = -100; // full duty forward, wheel at -1000 counts/s
    for (int i = 1; i < RUNAWAY_PERIODS; i++) {
        controller.update();
        zassert_equal(motor.speed, 255, "period %d", i);
        zassert_false(controller.tripped());
    }
    controller.update();
    zassert_true(controller.tripped());
    zassert_equal(motor.speed, 0);
    zassert_equal(motor.stop_calls, 1);

    int calls = motor.set_speed_calls;
    controller.update();
    zassert_equal(motor.set_speed_calls, calls, "stays stopped");
}

ZTEST(closed_loop_motor, test_runaway_backward)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 1.0f, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(-255);
    encoder.counts_per_read = 100;
    for (int i = 0; i < RUNAWAY_PERIODS; i++) {
        controller.update();
    }
    zassert_true(controller.tripped());
    zassert_equal(motor.speed, 0);
}

ZTEST(closed_loop_motor, test_runaway_clears_only_when_the_target_goes_through_zero)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 1.0f, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    encoder.counts_per_read = -100;
    for (int i = 0; i < RUNAWAY_PERIODS; i++) {
        controller.update();
    }
    zassert_true(controller.tripped());

    controller.set_speed(200); // another speed is not enough
    encoder.counts_per_read = 0;
    controller.update();
    zassert_true(controller.tripped());
    zassert_equal(motor.speed, 0);

    controller.set_speed(0);
    zassert_false(controller.tripped());
    controller.set_speed(255);
    controller.update();
    zassert_equal(motor.speed, 255, "drives again");
}

ZTEST(closed_loop_motor, test_stop_clears_runaway)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 1.0f, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    encoder.counts_per_read = -100;
    for (int i = 0; i < RUNAWAY_PERIODS; i++) {
        controller.update();
    }
    controller.stop();
    zassert_false(controller.tripped());
}

ZTEST(closed_loop_motor, test_runaway_needs_consecutive_periods)
{
    // One period without the condition starts the count again.
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 1.0f, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    for (int round = 0; round < 3; round++) {
        encoder.counts_per_read = -100;
        for (int i = 1; i < RUNAWAY_PERIODS; i++) {
            controller.update();
        }
        encoder.counts_per_read = 50; // the wheel comes round
        controller.update();
    }
    zassert_false(controller.tripped());
    zassert_equal(motor.speed, 255);
}

ZTEST(closed_loop_motor, test_no_runaway_without_full_duty)
{
    FakeMotor motor;
    FakeEncoder encoder;
    // 0.01 * 3000 counts/s of error is 30 duty: far from full.
    ClosedLoopMotorController controller(motor, encoder, 0.01f, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    encoder.counts_per_read = -100;
    for (int i = 0; i < 4 * RUNAWAY_PERIODS; i++) {
        controller.update();
    }
    zassert_false(controller.tripped());
    zassert_equal(motor.speed, 30);
}

ZTEST(closed_loop_motor, test_no_runaway_on_jitter_near_standstill)
{
    // -5 counts per period is -50 counts/s: under 5 % of 2000 counts/s, as
    // when the wheel is held still at full duty.
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 1.0f, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    encoder.counts_per_read = -5;
    for (int i = 0; i < 4 * RUNAWAY_PERIODS; i++) {
        controller.update();
    }
    zassert_false(controller.tripped());
}

ZTEST(closed_loop_motor, test_encoder_failure_restarts_the_runaway_count)
{
    FakeMotor motor;
    FakeEncoder encoder;
    ClosedLoopMotorController controller(motor, encoder, 1.0f, 0.0f, PERIOD_MS, MAX_COUNTS_PER_S);

    controller.set_speed(255);
    encoder.counts_per_read = -100;
    for (int i = 1; i < RUNAWAY_PERIODS; i++) {
        controller.update();
    }
    encoder.fails = true;
    controller.update(); // stops, resets the count
    encoder.fails = false;
    controller.update(); // resync only
    for (int i = 1; i < RUNAWAY_PERIODS; i++) {
        controller.update();
    }
    zassert_false(controller.tripped());
}

// A toy motor for the guard's purpose: the open-loop motor and its encoder
// together, the wheel speed proportional to the last duty (no lag), with the
// encoder's sign right or wrong.
class ToyDrive : public IMotorController, public IWheelEncoder {
public:
    // Counts/s per duty: about 1,900 counts/s at full duty, as the GM37's
    // rated 300 rpm at the main shaft.
    static constexpr float GAIN = 7.5f;

    bool wrong_sign = false;
    int duty = 0;

    bool set_speed(int new_speed) override
    {
        duty = new_speed;
        return true;
    }
    void stop() override { duty = 0; }
    bool read_counts(int32_t& counts) override
    {
        float counts_per_period = GAIN * static_cast<float>(duty) * PERIOD_MS / 1000.0f;
        counts = static_cast<int32_t>(wrong_sign ? -counts_per_period : counts_per_period);
        return true;
    }
};

// The firmware's placeholder gains and V_MAX (firmware/main/src/main.cpp).
const float FIRMWARE_KP = 0.022f;
const float FIRMWARE_KI = 0.44f;
const float FIRMWARE_MAX_COUNTS_PER_S = 1000.0f;

ZTEST(closed_loop_motor, test_runaway_trips_on_a_wrong_encoder_sign_at_low_speed)
{
    // A slow target still ends at full duty: the error only grows, so the
    // integral does too.
    ToyDrive drive;
    drive.wrong_sign = true;
    ClosedLoopMotorController controller(
        drive, drive, FIRMWARE_KP, FIRMWARE_KI, PERIOD_MS, FIRMWARE_MAX_COUNTS_PER_S);

    controller.set_speed(50);
    int periods = 0;
    while (!controller.tripped() && periods < 50) {
        controller.update();
        periods++;
    }
    zassert_true(controller.tripped(), "no trip after %d periods", periods);
    zassert_equal(drive.duty, 0);
    zassert_true(periods <= 20, "tripped only after %d periods", periods);
}

ZTEST(closed_loop_motor, test_no_runaway_with_the_right_encoder_sign)
{
    ToyDrive drive;
    ClosedLoopMotorController controller(
        drive, drive, FIRMWARE_KP, FIRMWARE_KI, PERIOD_MS, FIRMWARE_MAX_COUNTS_PER_S);

    controller.set_speed(255);
    for (int i = 0; i < 100; i++) {
        controller.update();
    }
    controller.set_speed(0);
    controller.set_speed(-255);
    for (int i = 0; i < 100; i++) {
        controller.update();
    }
    zassert_false(controller.tripped());
    zassert_true(drive.duty < 0, "still driving backwards");
}

ZTEST_SUITE(closed_loop_motor, NULL, NULL, NULL, NULL, NULL);
