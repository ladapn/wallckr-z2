#include "AutoSteering.h"
#include "Battery.h"
#include "ExpFilter.h"
#include "ExternalCommandDecoder.h"
#include "Motion.h"
#include "MotionConstants.h"
#include "OvladackaParser.h"
#include "Regulator.h"
#include "Robot.h"
#include "RobotPrinter.h"
#include "Sensing.h"
#include "simulated_uart.h"

#include <etl/array.h>
#include <math.h>
#include <zephyr/ztest.h>

/*
 * Closed-loop simulation of wall following: Robot, with the real regulator,
 * filter and steering set up with firmware/main's constants, drives a simple
 * model of the car past walls, one 100 ms tick at a time.
 *
 * The model is deliberately crude: it checks how the control loop behaves as
 * a whole, not the real car, so the tests use loose bounds. The car's
 * wheelbase (14 cm) and track (13 cm front, 15 cm rear) are measured; the
 * rest are assumptions:
 * - the car turns about a pivot point (the rear axle) along a path whose
 *   curvature is proportional to the servo's offset from center; full left
 *   lock gives AutoSteering's TURNING_RADIUS_CM (15 cm, a 43 degree lock on
 *   the 14 cm wheelbase), and the same per degree to the right;
 * - the three distance sensors sit together on the front axle, a wheelbase
 *   ahead of the pivot, each measuring along a ray (no beam width) as NewPing
 *   reads it: whole cm, and no wall within 200 cm reads as 200. Without that
 *   offset the loop never settles: a reading ahead of the pivot also says
 *   where the car is heading, which is the damping a distance-only
 *   controller needs;
 * - speed is proportional to the motor command, full speed (255) being about
 *   100 cm/s (the GM37's 300 rpm on a wheel about 6.4 cm across).
 *
 * Varying these, the tests also pass with the sensors 17 cm ahead of the
 * pivot and with a 20 cm full-lock radius (a 35 degree lock), at one or two
 * speed steps. With the sensors 10 cm ahead it oscillates at two speed
 * steps, with them at the pivot it never settles, and at three speed steps
 * (~59 cm/s) it oscillates unless the sensors are about 30 cm ahead. With
 * the sensors 20 cm ahead, the corner still works up to full-lock radii of
 * about 30 cm; wider, the corner turn, which starts 40 cm from the wall
 * ahead, runs into it.
 */

namespace {

// ZephyrUltrasonicSensor's filter for get_distance_filtered_cm().
constexpr int SONAR_FILTER_N = 4;

// firmware/main's constants.
constexpr int FILTER_N = 4;
constexpr int K_GAIN = 5;
constexpr int RIGHT_DISTANCE_SETPOINT_CM = 25;
constexpr int INSENSITIV_CM = 2;
constexpr int REGULATOR_ACTION_LIMIT_UP = 45;
constexpr int REGULATOR_ACTION_LIMIT_BOTTOM = -30;
constexpr unsigned long MAX_DISTANCE_CM = 200;

// Model.
constexpr uint32_t TICK_MS = 100;
constexpr float TICK_S = TICK_MS / 1000.0f;
constexpr int SUBSTEPS = 10;
constexpr float FULL_LOCK_RADIUS_CM = 15.0f;
constexpr float WHEELBASE_CM = 14.0f;
constexpr float SENSOR_OFFSET_CM = WHEELBASE_CM;
constexpr float FULL_SPEED_CM_PER_S = 100.0f;
constexpr float PI = 3.14159265f;

// Two "up" presses: 100 of 255, ~39 cm/s.
constexpr int SPEED_PRESSES = 2;

constexpr float radians(float degrees) { return degrees * PI / 180.0f; }
constexpr float degrees(float radians) { return radians * 180.0f / PI; }

struct Point {
    float x;
    float y;
};

struct Wall {
    Point a;
    Point b;
};

/**
 * Straight walls and the car's pose: the pivot's position, and a heading of
 * 0 along +x, positive to the left.
 */
class World {
    static constexpr size_t MAX_WALLS = 2;
    etl::array<Wall, MAX_WALLS> walls { };
    size_t wall_count = 0;

public:
    Point pivot;
    float heading = 0;

    World(Point start, etl::span<const Wall> new_walls)
        : pivot(start)
    {
        for (const auto& wall : new_walls) {
            walls[wall_count++] = wall;
        }
    }

    Point sensors() const
    {
        return { pivot.x + SENSOR_OFFSET_CM * cosf(heading), pivot.y + SENSOR_OFFSET_CM * sinf(heading) };
    }

    /**
     * Distance from the sensors to the nearest wall along a ray at `angle`
     * from the heading, or INFINITY if none.
     */
    float ray(float angle) const
    {
        Point origin = sensors();
        float dx = cosf(heading + angle);
        float dy = sinf(heading + angle);
        float nearest = INFINITY;

        for (size_t i = 0; i < wall_count; i++) {
            const Wall& wall = walls[i];
            float ex = wall.b.x - wall.a.x;
            float ey = wall.b.y - wall.a.y;
            float denominator = dx * ey - dy * ex;
            if (fabsf(denominator) < 1e-6f) {
                continue; // parallel
            }
            float wx = wall.a.x - origin.x;
            float wy = wall.a.y - origin.y;
            float along_ray = (wx * ey - wy * ex) / denominator;
            float along_wall = (wx * dy - wy * dx) / denominator;
            if (along_ray > 0 && along_wall >= 0 && along_wall <= 1 && along_ray < nearest) {
                nearest = along_ray;
            }
        }

        return nearest;
    }

    /** Distance from a point to the nearest wall. */
    float clearance(Point point) const
    {
        float nearest = INFINITY;
        for (size_t i = 0; i < wall_count; i++) {
            const Wall& wall = walls[i];
            float ex = wall.b.x - wall.a.x;
            float ey = wall.b.y - wall.a.y;
            float along_wall = ((point.x - wall.a.x) * ex + (point.y - wall.a.y) * ey) / (ex * ex + ey * ey);
            along_wall = along_wall < 0 ? 0 : (along_wall > 1 ? 1 : along_wall);
            float px = wall.a.x + along_wall * ex - point.x;
            float py = wall.a.y + along_wall * ey - point.y;
            float distance = sqrtf(px * px + py * py);
            nearest = distance < nearest ? distance : nearest;
        }
        return nearest;
    }

    /** Distance from the car (its pivot or its sensors) to the nearest wall. */
    float clearance() const
    {
        float at_pivot = clearance(pivot);
        float at_sensors = clearance(sensors());
        return at_pivot < at_sensors ? at_pivot : at_sensors;
    }

    /** Drive one tick with the given servo angle and motor command. */
    void step(int servo_angle, int motor_speed)
    {
        float speed = FULL_SPEED_CM_PER_S * static_cast<float>(motor_speed) / MAX_SPEED;
        float curvature = static_cast<float>(servo_angle - SERVO_CENTER)
            / static_cast<float>(SERVO_MAX_LEFT - SERVO_CENTER) / FULL_LOCK_RADIUS_CM;
        float dt = TICK_S / SUBSTEPS;

        for (int i = 0; i < SUBSTEPS; i++) {
            heading += speed * curvature * dt;
            pivot.x += speed * cosf(heading) * dt;
            pivot.y += speed * sinf(heading) * dt;
        }
    }
};

/** A distance sensor looking along a fixed angle from the car's heading. */
class SimulatedSonar : public IDistanceSensor {
    const World& world;
    float angle;
    ExpFilter<int, SONAR_FILTER_N> filter;

public:
    SimulatedSonar(const World& world, float angle_degrees)
        : world(world)
        , angle(radians(angle_degrees))
    {
    }

    bool trigger_measurement() override { return true; }

    unsigned long get_distance_raw_cm() override
    {
        float distance = world.ray(angle);
        return distance < static_cast<float>(MAX_DISTANCE_CM) ? static_cast<unsigned long>(distance)
                                                              : MAX_DISTANCE_CM;
    }

    unsigned long get_distance_filtered_cm() override
    {
        return static_cast<unsigned long>(filter.next(static_cast<int>(get_distance_raw_cm())));
    }
};

class NullStream : public IRobotIOStream {
public:
    int available() override { return 0; }
    int read() override { return -1; }
    size_t write(uint8_t) override { return 1; }
    size_t write(etl::span<const uint8_t> data) override { return data.size(); }
};

class FullBattery : public IBatterySensor {
public:
    uint16_t get_battery_voltage_adc() override { return 0; }
    uint16_t get_battery_voltage_mVDC() override { return UINT16_MAX; }
};

class NoCurrent : public ICurrentSensor {
public:
    uint16_t get_current_mA() override { return 0; }
};

class RecordingMotor : public IMotorController {
public:
    int speed = 0;
    bool set_speed(int new_speed) override
    {
        speed = new_speed;
        return true;
    }
    void stop() override { speed = 0; }
};

class RecordingServo : public ISteeringServo {
public:
    int angle = SERVO_CENTER;
    bool set_angle(int new_angle) override
    {
        angle = new_angle;
        return true;
    }
};

class NoIndicators : public IRobotIndicators {
public:
    int indicate_robot_state(RobotIndicatorState) override { return 0; }
    int indicate_battery_warning() override { return 0; }
};

/**
 * Robot, wired as firmware/main wires it, driving in a World. The speed is
 * set the way a user sets it, with ovladacka "up" commands.
 */
class Simulation {
    NullStream telemetry;
    RobotPrinter printer { telemetry };
    FullBattery battery_sensor;
    NoCurrent current_sensor;
    Battery battery { battery_sensor, current_sensor, printer, 0, 0 };
    SimulatedSonar front;
    SimulatedSonar right_front;
    SimulatedSonar right_center;
    DistanceSensors sensors { front, right_front, right_center };
    Sensing sensing { sensors, printer };
    RecordingMotor motor;
    RecordingServo servo;
    Motion motion { motor, servo };
    ExpFilter<int, FILTER_N> servo_filter;
    Regulator_P<int> regulator { K_GAIN, RIGHT_DISTANCE_SETPOINT_CM, INSENSITIV_CM, REGULATOR_ACTION_LIMIT_UP,
        REGULATOR_ACTION_LIMIT_BOTTOM };
    OvladackaParser parser;
    SimulatedUART commands;
    InputStreamParser* parsers[1] { &parser };
    ExternalCommandDecoder decoder { commands, parsers };
    NoIndicators indicators;
    uint32_t now_ms = 0;

public:
    World world;
    AutoSteering<int> steering { RIGHT_DISTANCE_SETPOINT_CM, regulator, servo_filter };
    Robot robot { sensing, battery, motion, steering, decoder, indicators };

    Simulation(Point start, etl::span<const Wall> walls)
        : front(world, 0)
        , right_front(world, -45)
        , right_center(world, -90)
        , world(start, walls)
    {
        for (int i = 0; i < SPEED_PRESSES; i++) {
            commands.write(etl::span<const uint8_t>(reinterpret_cast<const uint8_t*>(":a!"), 3));
        }
        while (commands.available() > 0) {
            robot.check_external_command();
        }
    }

    /** One tick of firmware/main's control loop, then the car moves. */
    void tick()
    {
        robot.perform_automatic_action(now_ms);
        robot.apply_motion_command();
        world.step(servo.angle, motor.speed);
        now_ms += TICK_MS;
    }
};

/** What a run did, overall and in its last SETTLED_TICKS. */
struct Run {
    static constexpr int SETTLED_TICKS = 100; // 10 s

    float min_clearance = INFINITY;
    float settled_min = INFINITY;
    float settled_max = 0;
    int avoiding_entries = 0;
    SteeringState final_state = SteeringState::FOLLOWING;
    float final_heading_degrees = 0;

    Run(Simulation& simulation, int ticks)
    {
        SteeringState previous = SteeringState::FOLLOWING;

        for (int i = 0; i < ticks; i++) {
            simulation.tick();

            float clearance = simulation.world.clearance();
            min_clearance = clearance < min_clearance ? clearance : min_clearance;
            if (i >= ticks - SETTLED_TICKS) {
                settled_min = clearance < settled_min ? clearance : settled_min;
                settled_max = clearance > settled_max ? clearance : settled_max;
            }

            auto state = simulation.steering.get_steering_state();
            if (state == SteeringState::AVOIDING && previous != SteeringState::AVOIDING) {
                avoiding_entries++;
            }
            previous = state;
        }

        final_state = previous;
        final_heading_degrees = degrees(simulation.world.heading);
    }
};

// Settled means within 3 cm of the setpoint: the regulator ignores errors up
// to INSENSITIV_CM (2 cm), and readings are whole cm.
constexpr float SETTLED_TOLERANCE_CM = 3;
// The car stays clear of the wall: half its 15 cm rear track plus a tyre,
// with no margin to spare beyond it.
constexpr float MIN_SAFE_CLEARANCE_CM = 10;
constexpr float HEADING_TOLERANCE_DEGREES = 5;

void assert_settled(const Run& run)
{
    zassert_true(run.settled_min >= RIGHT_DISTANCE_SETPOINT_CM - SETTLED_TOLERANCE_CM, "settled at %d cm",
        static_cast<int>(run.settled_min));
    zassert_true(run.settled_max <= RIGHT_DISTANCE_SETPOINT_CM + SETTLED_TOLERANCE_CM, "settled at %d cm",
        static_cast<int>(run.settled_max));
}

// A straight wall along y = 0, on the car's right.
constexpr Wall STRAIGHT_WALL[] = { { { -100, 0 }, { 100000, 0 } } };

// The same wall ending in an inside corner at x = 400: a wall ahead, which is
// on the car's right once it has turned left.
constexpr float CORNER_X_CM = 400;
constexpr Wall CORNER[] = { { { -100, 0 }, { CORNER_X_CM, 0 } }, { { CORNER_X_CM, 0 }, { CORNER_X_CM, 100000 } } };

constexpr int TICKS = 400; // 40 s

} // namespace

// Turning towards the wall, the car overshoots: the right-front reading
// briefly drops below its 15 cm avoiding threshold, and avoiding turns it
// back. Once is expected; more would mean it is bouncing off the wall.
ZTEST(wall_following_sim, test_closes_in_on_far_wall)
{
    Simulation simulation({ 0, 40 }, STRAIGHT_WALL);
    Run run(simulation, TICKS);

    assert_settled(run);
    zassert_true(run.avoiding_entries <= 1, "avoided %d times", run.avoiding_entries);
    zassert_true(fabsf(run.final_heading_degrees) <= HEADING_TOLERANCE_DEGREES, "heading %d deg",
        static_cast<int>(run.final_heading_degrees));
    zassert_true(run.min_clearance >= MIN_SAFE_CLEARANCE_CM, "came within %d cm", static_cast<int>(run.min_clearance));
}

ZTEST(wall_following_sim, test_backs_off_from_near_wall)
{
    Simulation simulation({ 0, 15 }, STRAIGHT_WALL);
    Run run(simulation, TICKS);

    assert_settled(run);
    zassert_true(fabsf(run.final_heading_degrees) <= HEADING_TOLERANCE_DEGREES, "heading %d deg",
        static_cast<int>(run.final_heading_degrees));
    zassert_equal(run.avoiding_entries, 0, "avoided %d times", run.avoiding_entries);
    zassert_true(run.min_clearance >= MIN_SAFE_CLEARANCE_CM, "came within %d cm", static_cast<int>(run.min_clearance));
}

// At the corner the car avoids the wall ahead, turns left and follows that
// wall instead.
ZTEST(wall_following_sim, test_turns_inside_corner)
{
    Simulation simulation({ 0, RIGHT_DISTANCE_SETPOINT_CM }, CORNER);
    Run run(simulation, TICKS);

    zassert_true(run.avoiding_entries >= 1, "never avoided the wall ahead");
    zassert_equal(run.final_state, SteeringState::FOLLOWING, "still avoiding");
    zassert_true(fabsf(run.final_heading_degrees - 90) <= HEADING_TOLERANCE_DEGREES, "heading %d deg",
        static_cast<int>(run.final_heading_degrees));
    assert_settled(run);
    zassert_true(run.min_clearance >= MIN_SAFE_CLEARANCE_CM, "came within %d cm", static_cast<int>(run.min_clearance));
}

ZTEST_SUITE(wall_following_sim, NULL, NULL, NULL, NULL, NULL);
