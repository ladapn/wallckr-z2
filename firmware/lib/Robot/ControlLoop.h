#ifndef CONTROL_LOOP_H
#define CONTROL_LOOP_H

#include "IRobotIOStream.h"
#include "Robot.h"

#include <stdint.h>

/**
 * What the control thread does each time it wakes, apart from waiting for
 * the events, feeding the watchdog and flushing telemetry, which are the
 * target's (see "Scheduling" in CLAUDE.md). The thread owns the robot, so
 * nothing here needs locking.
 */
class ControlLoop {
public:
    // Events the control thread waits on.
    static constexpr uint32_t TICK_EVENT = 1U << 0;
    static constexpr uint32_t COMMAND_EVENT = 1U << 1;
    static constexpr uint32_t LINK_LOST_EVENT = 1U << 2;
    static constexpr uint32_t ALL_EVENTS = TICK_EVENT | COMMAND_EVENT | LINK_LOST_EVENT;

    // Automatic action every tick, status check every 10th tick (v1's
    // 100 ms and 1000 ms), starting with the first.
    static constexpr uint32_t STATUS_CHECK_TICKS = 10;

    /**
     * @param[in] robot the robot to run
     * @param[in] command_stream the stream its commands arrive on
     */
    ControlLoop(Robot& robot, IRobotIOStream& command_stream)
        : robot(robot)
        , command_stream(command_stream)
    {
    }

    /**
     * Handle one wake of the control thread.
     * @param[in] events the events that woke it (any of the *_EVENT bits)
     * @param[in] now_ms current system time in ms
     */
    void on_wake(uint32_t events, uint32_t now_ms)
    {
        // Each call applies at most one command; drain the bytes that are
        // there now rather than leaving them for the next tick. Bytes can
        // arrive while this runs (on Zephyr the Bluetooth RX thread has a
        // higher priority than the control thread). Each call reads at least
        // one byte, so as many calls as there were bytes read them all; bytes
        // that arrived meanwhile posted another COMMAND event, so the next
        // wake handles them. That keeps this finite even if bytes keep
        // coming.
        for (int calls = command_stream.available(); calls > 0 && command_stream.available() > 0; calls--) {
            robot.check_external_command();
        }
        // After the commands that arrived before the drop, so none of them
        // restarts the motor.
        if (events & LINK_LOST_EVENT) {
            robot.on_link_lost();
        }

        if (events & TICK_EVENT) {
            if (tick % STATUS_CHECK_TICKS == 0) {
                robot.perform_status_check(now_ms);
            }
            robot.perform_automatic_action(now_ms);
            tick++;
        }

        robot.apply_motion_command();
    }

private:
    Robot& robot;
    IRobotIOStream& command_stream;
    uint32_t tick = 0;
};

#endif // CONTROL_LOOP_H
