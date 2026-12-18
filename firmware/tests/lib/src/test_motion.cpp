#include "IMotorController.h"
#include "ISteeringServo.h"
#include "Motion.h"

#include <zephyr/ztest.h>

namespace {

// Fail the next `failures` calls, then succeed.
class FlakyMotorController : public IMotorController {
public:
    int failures = 0;
    int set_speed_calls = 0;
    int last_speed = 0;

    bool set_speed(int speed) override
    {
        set_speed_calls++;
        if (failures > 0) {
            failures--;
            return false;
        }
        last_speed = speed;
        return true;
    }
    void stop() override { }
};

class FlakySteeringServo : public ISteeringServo {
public:
    int failures = 0;
    int set_angle_calls = 0;
    int last_angle = 0;

    bool set_angle(int angle) override
    {
        set_angle_calls++;
        if (failures > 0) {
            failures--;
            return false;
        }
        last_angle = angle;
        return true;
    }
};

} // namespace

ZTEST(motion, test_unchanged_speed_is_not_rewritten)
{
    FlakyMotorController motor;
    FlakySteeringServo servo;
    Motion motion(motor, servo);

    zassert_true(motion.set_speed(100));
    zassert_false(motion.set_speed(100));
    zassert_equal(motor.set_speed_calls, 1);
}

ZTEST(motion, test_failed_speed_is_retried)
{
    FlakyMotorController motor;
    FlakySteeringServo servo;
    Motion motion(motor, servo);

    motor.failures = 1;
    zassert_false(motion.set_speed(100));
    zassert_true(motion.set_speed(100));
    zassert_equal(motor.set_speed_calls, 2);
    zassert_equal(motor.last_speed, 100);
}

// A failed write may leave the hardware half changed (the motor adapter sets
// the direction before the duty), so going back to the previous speed must
// be written too.
ZTEST(motion, test_previous_speed_is_rewritten_after_failure)
{
    FlakyMotorController motor;
    FlakySteeringServo servo;
    Motion motion(motor, servo);

    zassert_true(motion.set_speed(100));
    motor.failures = 1;
    zassert_false(motion.set_speed(-100));
    zassert_true(motion.set_speed(100));
    zassert_equal(motor.set_speed_calls, 3);
    zassert_equal(motor.last_speed, 100);
}

ZTEST(motion, test_unchanged_angle_is_not_rewritten)
{
    FlakyMotorController motor;
    FlakySteeringServo servo;
    Motion motion(motor, servo);

    zassert_true(motion.set_angle(80));
    zassert_false(motion.set_angle(80));
    zassert_equal(servo.set_angle_calls, 1);
}

ZTEST(motion, test_failed_angle_is_retried)
{
    FlakyMotorController motor;
    FlakySteeringServo servo;
    Motion motion(motor, servo);

    servo.failures = 1;
    zassert_false(motion.set_angle(80));
    zassert_true(motion.set_angle(80));
    zassert_equal(servo.set_angle_calls, 2);
    zassert_equal(servo.last_angle, 80);
}

ZTEST(motion, test_previous_angle_is_rewritten_after_failure)
{
    FlakyMotorController motor;
    FlakySteeringServo servo;
    Motion motion(motor, servo);

    zassert_true(motion.set_angle(80));
    servo.failures = 1;
    zassert_false(motion.set_angle(120));
    zassert_true(motion.set_angle(80));
    zassert_equal(servo.set_angle_calls, 3);
    zassert_equal(servo.last_angle, 80);
}

ZTEST_SUITE(motion, NULL, NULL, NULL, NULL, NULL);
