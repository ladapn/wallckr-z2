#ifndef CLOSED_LOOP_MOTOR_CONTROLLER_H
#define CLOSED_LOOP_MOTOR_CONTROLLER_H

#include "IMotorController.h"
#include "IWheelEncoder.h"
#include "PiController.h"

#include <stdint.h>

/**
 * IMotorController that regulates the motor speed with the wheel encoder.
 *
 * It wraps an open-loop IMotorController, whose speed is a PWM duty. The speed
 * given to set_speed() becomes a target, in the same [-255, 255] range but now
 * meaning a fraction of max_counts_per_s; update(), called once per period,
 * measures the speed and sets the duty from a PI controller.
 *
 * A target of 0, stop(), a failed encoder read and a failed duty write all set
 * the duty to 0 at once and reset the controller, so the motor never runs on
 * stale data. After a failed encoder read the loop drives again from the
 * second good read on, since the first one covers more than one period.
 *
 * Runaway guard: if, on every period for RUNAWAY_MS, the duty comes out at
 * full in the target's direction while the wheel turns clearly the other way,
 * the encoder's sign is almost certainly wrong (the loop would then drive at
 * full duty for ever). The motor stops instead of taking the last of those
 * duties, so it has run at full duty for one period less than RUNAWAY_MS, and
 * stays stopped until the target goes through 0.
 */
class ClosedLoopMotorController : public IMotorController {
    static constexpr int MAX_SPEED = 255;
    // How long the runaway condition must last, in consecutive periods. A
    // start or a reversal shows it only briefly: after a stop, the wheel
    // coasts the old way for well under this, and the reverse duty starts
    // far from full.
    static constexpr int RUNAWAY_MS = 500;
    // How far the other way counts as "clearly": a fraction of
    // max_counts_per_s, to ignore jitter around standstill.
    static constexpr float RUNAWAY_SPEED_FRACTION = 0.05f;

    IMotorController& motor;
    IWheelEncoder& encoder;
    PiController controller;
    float counts_per_s_per_count;
    float max_counts_per_s;
    int target_speed = 0;
    // The next encoder read only re-establishes the period's start.
    bool resync = false;
    int runaway_periods;
    int runaway_count = 0;
    bool runaway = false;

    void stop_motor();
    [[nodiscard]] bool is_runaway(int duty, float measured_counts_per_s) const;

public:
    /**
     * Constructor method
     * @param[in] open_loop_motor motor controller taking a PWM duty
     * @param[in] wheel_encoder encoder on the same motor
     * @param[in] kp proportional gain, duty per count/s of speed error
     * @param[in] ki integral gain, duty per count/s of speed error and second
     * @param[in] period_ms time between calls of update(), in ms; > 0
     * @param[in] max_counts_per_s speed that set_speed(255) asks for, in
     * encoder counts per second; > 0
     */
    ClosedLoopMotorController(IMotorController& open_loop_motor, IWheelEncoder& wheel_encoder, float kp, float ki,
        int period_ms, float max_counts_per_s);

    /**
     * Set the target speed; the duty follows on the next update(), except that
     * 0 stops the motor at once
     * @param[in] speed desired speed in the range [-255, 255], as a fraction of
     * max_counts_per_s
     * @return true if the speed is in range, false otherwise
     */
    bool set_speed(int speed) override;

    /**
     * Stop the motor at once and reset the controller
     */
    void stop() override;

    /**
     * Measure the speed and set the duty; call once per period, at the same
     * point of each period, before any work of varying length, so every
     * encoder reading covers one period
     */
    void update();

    /**
     * @return true if the runaway guard stopped the motor; cleared when the
     * target goes to 0
     */
    [[nodiscard]] bool tripped() const { return runaway; }
};

#endif // CLOSED_LOOP_MOTOR_CONTROLLER_H
