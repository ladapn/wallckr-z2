#include "ClosedLoopMotorController.h"

// The minimal C++ library has no <cmath>, so the C header it is.
#include <math.h> // NOLINT(modernize-deprecated-headers)

ClosedLoopMotorController::ClosedLoopMotorController(IMotorController& open_loop_motor,
    IWheelEncoder& wheel_encoder, float kp, float ki, int period_ms, float max_counts_per_s)
    : motor(open_loop_motor)
    , encoder(wheel_encoder)
    , controller(kp, ki, static_cast<float>(period_ms) / 1000.0f, static_cast<float>(-MAX_SPEED),
          static_cast<float>(MAX_SPEED))
    , counts_per_s_per_count(1000.0f / static_cast<float>(period_ms))
    , max_counts_per_s(max_counts_per_s)
    , runaway_periods((RUNAWAY_MS + period_ms - 1) / period_ms)
{
}

bool ClosedLoopMotorController::set_speed(int speed)
{
    if (speed < -MAX_SPEED || speed > MAX_SPEED) {
        return false;
    }

    target_speed = speed;
    if (speed == 0) {
        stop_motor();
        runaway = false;
    }
    return true;
}

void ClosedLoopMotorController::stop()
{
    target_speed = 0;
    stop_motor();
    runaway = false;
}

void ClosedLoopMotorController::stop_motor()
{
    motor.stop();
    controller.reset();
    runaway_count = 0;
}

bool ClosedLoopMotorController::is_runaway(int duty, float measured_counts_per_s) const
{
    float direction = target_speed > 0 ? 1.0f : -1.0f;
    bool duty_at_full = static_cast<float>(duty) * direction >= static_cast<float>(MAX_SPEED);
    bool turning_the_other_way = measured_counts_per_s * direction < -RUNAWAY_SPEED_FRACTION * max_counts_per_s;
    return duty_at_full && turning_the_other_way;
}

void ClosedLoopMotorController::update()
{
    // Read on every period, also while stopped, so the next reading covers
    // exactly one period.
    int32_t counts = 0;
    if (!encoder.read_counts(counts)) {
        stop_motor();
        resync = true;
        return;
    }

    if (resync) {
        resync = false;
        return;
    }

    if (target_speed == 0 || runaway) {
        return;
    }

    float target_counts_per_s = static_cast<float>(target_speed) * max_counts_per_s / MAX_SPEED;
    float measured_counts_per_s = static_cast<float>(counts) * counts_per_s_per_count;
    int duty = static_cast<int>(lroundf(controller.update(target_counts_per_s, measured_counts_per_s)));

    runaway_count = is_runaway(duty, measured_counts_per_s) ? runaway_count + 1 : 0;
    if (runaway_count >= runaway_periods) {
        stop_motor();
        runaway = true;
        return;
    }

    // A failed write may leave the driver half-applied (direction without
    // duty), so stop rather than wait for the next period.
    if (!motor.set_speed(duty)) {
        stop_motor();
    }
}
