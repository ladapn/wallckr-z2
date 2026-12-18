#include "Motion.h"

bool Motion::set_speed(int speed)
{
    if (disabled) {
        return false;
    }

    if (prev_speed == speed) {
        return false;
    }

    // A failed write may have changed part of the motor state, so forget
    // the speed and write the next command whatever it is.
    if (!motor.set_speed(speed)) {
        prev_speed.reset();
        return false;
    }
    prev_speed = speed;
    return true;
}

bool Motion::set_angle(int angle)
{
    if (disabled) {
        return false;
    }

    if (old_servo == angle) {
        return false;
    }

    // A failed write leaves the servo in an unknown state, so forget the
    // angle and write the next command whatever it is.
    if (!steering_servo.set_angle(angle)) {
        old_servo.reset();
        return false;
    }
    old_servo = angle;
    return true;
}

bool Motion::set_speed_and_angle(int speed, int angle)
{
    bool retval = set_speed(speed);
    bool retval2 = set_angle(angle);

    return retval && retval2;
}
