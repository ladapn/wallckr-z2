#include "Motion.h"

bool Motion::set_speed(int speed)
{
    if (disabled) {
        return false;
    }

    if (prev_speed == speed) {
        return false;
    }

    // Remember the speed only once it's applied, so a failed write is
    // retried with the next command.
    if (!motor.set_speed(speed)) {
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

    // Remember the angle only once it's applied, so a failed write is
    // retried with the next command.
    if (!steering_servo.set_angle(angle)) {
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
