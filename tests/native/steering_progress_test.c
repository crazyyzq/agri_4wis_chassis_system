/* Host regression for the production C shaper, with no hardware or test
 * framework. Build with motion_setpoint_shaper.c and the config/common/control
 * include directories, then run the executable (assertions must be enabled). */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <float.h>
#include <string.h>
#include <math.h>

#include "ecu_config.h"
#include "motion_setpoint_shaper.h"
#include "four_wheel_kinematics.h"

static FILE *trace_file;
static const char *scenario = "fixed";
static unsigned sample;
static unsigned total_samples;
static double maximum_speed;
static double maximum_acceleration;
static double maximum_published_acceleration;
static double last_published_velocity[4];
static uint32_t last_period_ms;
static const char *last_scenario;

/* Check the published displacement against one common vector. The allowed
 * two-count discrepancy accounts for independently rounded integer outputs,
 * not a tunable physical following-error allowance. */
static int coupled(const int64_t direction[4], const int64_t delta[4])
{
    unsigned leader = 0;
    for (unsigned i = 1; i < 4; ++i) {
        if (llabs(direction[i]) > llabs(direction[leader])) {
            leader = i;
        }
    }
    for (unsigned i = 0; i < 4; ++i) {
        if (direction[leader] == 0) {
            if (delta[i] != 0) { return 0; }
        } else if (llabs(delta[i] * direction[leader] -
                         delta[leader] * direction[i]) >
                   2 * llabs(direction[leader])) {
            return 0;
        }
    }
    return 1;
}

static int64_t magnitude(int64_t value)
{
    return value < 0 ? -value : value;
}

static void tick(int32_t position[4], const int32_t target[4],
                 int32_t velocity[4], uint32_t dt_ms)
{
    int32_t next[4], next_velocity[4], speed;
    motion_steer_follow_band_t band;
    assert(motion_setpoint_shape_steering_group(
        position, target, velocity, dt_ms, next, next_velocity, &speed, &band));
    uint32_t bounded_dt = dt_ms == 0 ? 1 : dt_ms;
    if (bounded_dt > ECU_CANOPEN_STEER_SHAPER_MAX_ELAPSED_MS) {
        bounded_dt = ECU_CANOPEN_STEER_SHAPER_MAX_ELAPSED_MS;
    }
    int64_t direction[4], old_direction[4], delta[4];
    for (unsigned i = 0; i < 4; ++i) {
        direction[i] = (int64_t)target[i] - position[i];
        old_direction[i] = velocity[i];
        delta[i] = (int64_t)next[i] - position[i];
    }
    int new_path = coupled(direction, delta);
    int old_path = coupled(old_direction, delta);
    if (!new_path && !old_path) {
        fprintf(stderr, "FAIL independent-axis motion: %s sample %u\n", scenario, sample);
        assert(0);
    }
    for (unsigned i = 0; i < 4; ++i) {
        assert(magnitude(next[i]) <= ECU_CANOPEN_STEER_MAX_POSITION_COUNTS);
        assert(magnitude(next_velocity[i]) <= ECU_STEER_MAX_POSITION_COUNTS_PER_SEC);
        /* Allow one count/s of integer rounding, or the explicit final
         * zero-speed settle tolerance, in addition to acceleration * dt. */
        assert(magnitude((int64_t)next_velocity[i] - velocity[i]) <=
               (int64_t)ECU_STEER_PROFILE_ACCEL_COUNTS_PER_SEC2 * bounded_dt / 1000 +
               ECU_CANOPEN_STEER_TARGET_VELOCITY_SETTLE_COUNTS_PER_SEC + 1);
        double sample_speed = (double)magnitude(delta[i]) * 1000.0 / bounded_dt;
        double sample_accel = (double)magnitude((int64_t)next_velocity[i] - velocity[i]) *
                              1000.0 / bounded_dt;
        double published_velocity = (double)delta[i] * 1000.0 / bounded_dt;
        if (last_scenario == scenario) {
            double delta_velocity = fabs(published_velocity - last_published_velocity[i]);
            double quantization = 1000.0 / bounded_dt + 1000.0 / last_period_ms;
            /* Check the actual position stream, not merely its saved virtual
             * velocity. A mixed integration scheme used to pass the latter
             * while injecting a 1.5x acceleration discontinuity. */
            assert(delta_velocity <=
                (double)ECU_STEER_PROFILE_ACCEL_COUNTS_PER_SEC2 * bounded_dt / 1000.0 +
                quantization + 1.0);
            double acceleration = delta_velocity * 1000.0 / bounded_dt;
            if (acceleration > maximum_published_acceleration) {
                maximum_published_acceleration = acceleration;
            }
        }
        last_published_velocity[i] = published_velocity;
        if (sample_speed > maximum_speed) { maximum_speed = sample_speed; }
        if (sample_accel > maximum_acceleration) { maximum_acceleration = sample_accel; }
        if (trace_file != NULL) {
            fprintf(trace_file, "%s,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d\n",
                    scenario, sample, (unsigned)dt_ms, i + 5,
                    position[i], target[i], next[i], velocity[i], next_velocity[i],
                    new_path, old_path);
        }
    }
    last_period_ms = bounded_dt;
    last_scenario = scenario;
    ++sample;
    ++total_samples;
    memcpy(position, next, sizeof(next));
    memcpy(velocity, next_velocity, sizeof(next_velocity));
}

static void stable_segment(const int32_t origin[4], const int32_t target[4],
                           uint32_t dt_ms)
{
    int32_t position[4], velocity[4] = {0};
    memcpy(position, origin, sizeof(position));
    unsigned leader = 0;
    for (unsigned i = 1; i < 4; ++i) {
        if (magnitude((int64_t)target[i] - origin[i]) >
            magnitude((int64_t)target[leader] - origin[leader])) {
            leader = i;
        }
    }
    int arrival[4] = {-1, -1, -1, -1};
    double maximum_progress_error = 0.0;
    for (int cycle = 0; cycle < 20000; ++cycle) {
        tick(position, target, velocity, dt_ms);
        for (unsigned i = 0; i < 4; ++i) {
            int64_t distance = (int64_t)target[i] - origin[i];
            int64_t lead_distance = (int64_t)target[leader] - origin[leader];
            /* Equivalent position error of the normalized progress, allowing
             * count quantization over a long segment. Not a mirrored model. */
            int64_t cross = ((int64_t)position[i] - origin[i]) * lead_distance -
                            ((int64_t)position[leader] - origin[leader]) * distance;
            assert(magnitude(cross) <= magnitude(lead_distance) * 120);
            if (magnitude(distance) > ECU_CANOPEN_STEER_TARGET_HOLD_COUNTS) {
                double progress_error = (double)magnitude(cross) /
                    ((double)magnitude(lead_distance) * (double)magnitude(distance));
                if (progress_error > maximum_progress_error) {
                    maximum_progress_error = progress_error;
                }
            }
            if (distance == 0) {
                assert(position[i] == origin[i]);
            } else if (position[i] == target[i] && arrival[i] < 0) {
                arrival[i] = cycle;
            }
        }
        if (memcmp(position, target, sizeof(position)) == 0) {
            for (unsigned i = 0; i < 4; ++i) {
                if (magnitude((int64_t)target[i] - origin[i]) >
                    ECU_CANOPEN_STEER_TARGET_HOLD_COUNTS) {
                    assert(arrival[i] == arrival[leader]);
                }
            }
            printf("PASS common progress/arrival, dt=%u ms, %d cycles, "
                   "max progress difference=%.6f percentage points\n",
                   (unsigned)dt_ms, cycle + 1, maximum_progress_error * 100.0);
            return;
        }
    }
    assert(!"stationary target failed to converge");
}

static void retargets(void)
{
    int32_t position[4] = {0}, velocity[4] = {0};
    int32_t target[4] = {0};
    for (int cycle = 0; cycle < 3000; ++cycle) {
        /* Continuous unequal-angle joystick sweeps, including changed axis
         * ratios and sign reversals while the previous command is in flight. */
        int phase = cycle % 160;
        int32_t sweep = phase < 80 ? phase * 8000 - 320000 :
                                    960000 - phase * 8000;
        target[0] = sweep;
        target[1] = sweep / 2 + 3000;
        target[2] = -sweep / 3;
        target[3] = -sweep * 3 / 4;
        tick(position, target, velocity, 20);
    }
    memset(target, 0, sizeof(target));
    for (int cycle = 0; cycle < 1500; ++cycle) {
        tick(position, target, velocity, 20);
    }
    assert(memcmp(position, target, sizeof(position)) == 0);
    for (unsigned i = 0; i < 4; ++i) {
        assert(velocity[i] == 0);
    }
    puts("PASS continuous retarget/reversal and return to center");
}

static void argument_and_hold_checks(void)
{
    int32_t position[4] = {0}, target[4] = {0}, velocity[4] = {0};
    int32_t output[4], output_velocity[4], speed;
    motion_steer_follow_band_t band;
    assert(!motion_setpoint_shape_steering_group(
        NULL, target, velocity, 20, output, output_velocity, &speed, &band));
    target[0] = INT32_MAX;
    assert(!motion_setpoint_shape_steering_group(
        position, target, velocity, 20, output, output_velocity, &speed, &band));
    target[0] = INT32_MIN;
    assert(!motion_setpoint_shape_steering_group(
        position, target, velocity, 20, output, output_velocity, &speed, &band));
    target[0] = 0;
    for (int i = 0; i < 100; ++i) {
        tick(position, target, velocity, 0);
        assert(memcmp(position, target, sizeof(position)) == 0);
    }
    puts("PASS invalid input, zero interval and stationary hold");
}

static void settle(int32_t position[4], int32_t velocity[4], const int32_t target[4])
{
    for (unsigned n = 0; n < 2000; ++n) {
        tick(position, target, velocity, 20);
        if (memcmp(position, target, 4 * sizeof(int32_t)) == 0 &&
            velocity[0] == 0 && velocity[1] == 0 && velocity[2] == 0 && velocity[3] == 0) {
            return;
        }
    }
    fprintf(stderr, "FAIL convergence: %s\n", scenario);
    assert(0);
}

static void ackermann_sweeps(int reverse, int variable_width, int small_angle)
{
    int32_t position[4] = {0}, velocity[4] = {0}, target[4];
    four_wheel_kinematics_geometry_t geometry = {2880.0f, 1980.0f, 2880.0f};
    const uint32_t periods[] = {18, 20, 22, 20, 45, 20, 120, 20};
    for (unsigned n = 0; n < 3000; ++n) {
        if (variable_width) {
            geometry.track_width_mm = 2430.0f + 450.0f * sinf((float)n * 0.005f);
        }
        float angle = (small_angle ? 0.25f : 50.0f) * sinf((float)n * 0.04f);
        four_wheel_kinematics_output_t output;
        if (reverse) {
            four_wheel_kinematics_build_reverse_ackermann(-0.5f, angle, &geometry, &output);
        } else {
            four_wheel_kinematics_build_ackermann(0.5f, angle, &geometry, &output);
        }
        for (unsigned i = 0; i < 4; ++i) {
            target[i] = (int32_t)lroundf(output.target_steer_deg[i] *
                ECU_STEER_COUNTS_PER_OUTPUT_REV / 360.0f);
        }
        tick(position, target, velocity, variable_width ? periods[n % 8] : 20);
    }
    memset(target, 0, sizeof(target));
    settle(position, velocity, target);
    printf("PASS %s (production Ackermann kinematics + shaper)\n", scenario);
}

static void target_changes(void)
{
    int32_t position[4] = {0}, velocity[4] = {0};
    const int32_t targets[][4] = {
        {408333, 204166, -204166, -408333},
        {-204166, -408333, 408333, 204166},
        {12000, 0, 6000, -12000},
        {-12000, 6000, 0, 12000},
        {680556, 400000, -400000, -680556},
        {0, 0, 0, 0}
    };
    for (unsigned pass = 0; pass < 20; ++pass) {
        for (unsigned stage = 0; stage < sizeof(targets) / sizeof(targets[0]); ++stage) {
            for (unsigned n = 0; n < 25; ++n) {
                tick(position, targets[stage], velocity, 20);
            }
        }
    }
    settle(position, velocity, targets[5]);
    puts("PASS repeated early reversal, ratio change, stopped axis and close retarget");
}

static void mechanical_linkage(int reverse, float width, int pattern, int capture)
{
    int32_t position[4] = {0}, velocity[4] = {0}, target[4];
    if (capture == 1) {
        position[0] = 1225000; position[1] = -1225000;
        position[2] = 1225000; position[3] = -1225000;
    } else if (capture == 2) {
        /* A direct-steering path crossing zero with all four wheels moving
         * the same way must not suddenly reverse the rear velocities. */
        for (unsigned i = 0; i < 4; ++i) { velocity[i] = 50000; }
    }
    four_wheel_kinematics_geometry_t geometry = {2880.0f, width, 2880.0f};
    unsigned linked_samples = 0, capture_samples = 0;
    double worst_angle_error = 0, worst_acceleration = 0;
    double previous_published_velocity[4] = {0};
    unsigned previous_dt = 20;
    bool previous_linked = false;
    for (unsigned n = 0; n < 7000; ++n) {
        float angle = n >= 5000 ? 0.0f :
            pattern == 0 ? 50.0f * sinf(n * 0.025f) :
            pattern == 1 ? (n % 41 < 20 ? 50.0f : -50.0f) :
            pattern == 2 ? 0.25f * sinf(n * 0.09f) :
            pattern == 3 ? (n < 2500 ? 35.0f : -35.0f) :
            (float)((n * 7919U % 10001U) - 5000.0f) / 100.0f;
        four_wheel_kinematics_output_t request;
        if (reverse) {
            four_wheel_kinematics_build_reverse_ackermann(-0.5f, angle, &geometry, &request);
        } else {
            four_wheel_kinematics_build_ackermann(0.5f, angle, &geometry, &request);
        }
        float scale = ECU_STEER_COUNTS_PER_OUTPUT_REV / 360.0f;
        for (unsigned i = 0; i < 4; ++i) {
            target[i] = (int32_t)lroundf(request.target_steer_deg[i] * scale);
        }
        int32_t next[4], speed, next_velocity[4];
        motion_steer_follow_band_t band;
        bool linked;
        uint32_t dt = pattern == 4 ? (n % 19 == 0 ? 120 : 18 + n % 5) : 20;
        assert(motion_setpoint_shape_ackermann(position, target, velocity,
            geometry.wheelbase_mm, geometry.track_width_mm, scale, dt,
            next, next_velocity, &speed, &band, &linked));
        if (linked) {
            ++linked_samples;
            /* Independent inverse ICR geometry from front-right angle. Avoid
             * the request generator's tiny-input deadzone when checking the
             * continuous trajectory between joystick samples. */
            float tangent = tanf((float)next[0] / scale * 0.017453292519943295f);
            float curvature = tangent / (1440.0f - width * 0.5f * tangent);
            for (unsigned i = 0; i < 4; ++i) {
                float x = i < 2 ? 1440.0f : -1440.0f;
                float y = (i == 1 || i == 2) ? width * 0.5f : -width * 0.5f;
                float expected_angle = atan2f(curvature * x, 1.0f - curvature * y) *
                                       57.29577951308232f;
                double difference = fabs(next[i] / scale - expected_angle);
                if (difference > worst_angle_error) { worst_angle_error = difference; }
                if (difference >= 0.001) {
                    fprintf(stderr, "geometry n=%u node=%u angle=%f virtual=%f diff=%f\n",
                        n, i + 5, next[i] / scale, expected_angle, difference);
                }
                assert(difference < 0.001); /* count rounding, not physical tracking */
            }
        } else { ++capture_samples; }
        unsigned bounded_dt = dt > 60 ? 60 : dt;
        for (unsigned i = 0; i < 4; ++i) {
            double acceleration = magnitude((int64_t)next_velocity[i] - velocity[i]) *
                                  1000.0 / bounded_dt;
            if (acceleration > worst_acceleration) { worst_acceleration = acceleration; }
            assert(magnitude(next[i]) <= ECU_CANOPEN_STEER_MAX_POSITION_COUNTS);
            assert(magnitude(next_velocity[i]) <= ECU_STEER_MAX_POSITION_COUNTS_PER_SEC);
            assert(acceleration <= 550000); /* quantization + capture handover */
            double published_velocity = ((double)next[i] - position[i]) *
                                        1000.0 / bounded_dt;
            if (linked && previous_linked) {
                double quantization = 1000.0 / previous_dt + 1000.0 / bounded_dt;
                assert(fabs(published_velocity - previous_published_velocity[i]) <=
                    ECU_STEER_PROFILE_ACCEL_COUNTS_PER_SEC2 * bounded_dt / 1000.0 +
                    quantization + 1.0);
            }
            previous_published_velocity[i] = published_velocity;
            if (trace_file) {
                fprintf(trace_file, "rack_%d_%d_%d,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d\n",
                    reverse, (int)width, pattern, n, dt, i + 5,
                    position[i], target[i], next[i], velocity[i], next_velocity[i], linked, !linked);
            }
        }
        previous_dt = bounded_dt;
        previous_linked = linked;
        memcpy(position, next, sizeof(next));
        memcpy(velocity, next_velocity, sizeof(next_velocity));
    }
    if (linked_samples <= 5000) {
        fprintf(stderr, "link capture failed reverse=%d width=%f pattern=%d capture=%d linked=%u\n",
            reverse, width, pattern, capture, linked_samples);
    }
    assert(linked_samples > 5000);
    if (capture == 0) {
        assert(capture_samples == 0); /* no hidden independent-axis fallback */
    }
    for (unsigned i = 0; i < 4; ++i) {
        assert(position[i] == 0 && velocity[i] == 0);
    }
    printf("PASS rack reverse=%d width=%.0f pattern=%d linked=%u capture=%u "
           "geometry_error=%.6f deg max_accel=%.1f\n", reverse, width, pattern,
           linked_samples, capture_samples, worst_angle_error, worst_acceleration);
}

int main(int argc, char **argv)
{
    if (argc > 1) {
        trace_file = fopen(argv[1], "w");
        assert(trace_file != NULL);
        fputs("scenario,sample,dt_ms,node,previous_count,target_count,command_count,"
              "previous_velocity_count_s,velocity_count_s,new_path_coupled,old_path_coupled\n",
              trace_file);
    }
    const int32_t zero[4] = {0};
    const int32_t thirty_fifteen[4] = {408333, 204166, -204166, -408333};
    const int32_t small[4] = {12000, 6000, -6000, -12000};
    const int32_t uneven[4] = {100000, -50000, 230000, -200000};
    const int32_t target[4] = {500000, 150000, 230000, -300000};
    scenario = "thirty_fifteen";
    stable_segment(zero, thirty_fifteen, 20);
    scenario = "small_step";
    stable_segment(zero, small, 20);
    scenario = "uneven_origin";
    stable_segment(uneven, target, 20);
    scenario = "uneven_return";
    stable_segment(target, uneven, 20);
    scenario = "two_ms";
    stable_segment(zero, thirty_fifteen, 2);
    scenario = "scheduler_gap";
    stable_segment(zero, thirty_fifteen, 1000); /* scheduler delay is bounded */
    const int32_t fine[4] = {1361, 680, -680, -1361};
    const int32_t equal[4] = {680556, 680556, -680556, -680556};
    const int32_t crab_origin[4] = {1225000, -1225000, 1225000, -1225000};
    scenario = "small_0p1_degree";
    stable_segment(zero, fine, 20);
    scenario = "equal_50_degree";
    stable_segment(zero, equal, 20);
    scenario = "from_90_degree_posture";
    stable_segment(crab_origin, thirty_fifteen, 20);
    scenario = "ratio_retarget";
    target_changes();
    scenario = "linear_sweeps";
    retargets();
    scenario = "forward_ackermann";
    ackermann_sweeps(0, 0, 0);
    scenario = "reverse_ackermann";
    ackermann_sweeps(1, 0, 0);
    scenario = "width_and_scheduler_jitter";
    ackermann_sweeps(0, 1, 0);
    scenario = "small_joystick_reversal";
    ackermann_sweeps(0, 0, 1);
    scenario = "input_validation";
    argument_and_hold_checks();
    for (int reverse = 0; reverse <= 1; ++reverse) {
        for (int pattern = 0; pattern < 5; ++pattern) {
            mechanical_linkage(reverse, 1980, pattern, 0);
            mechanical_linkage(reverse, 2880, pattern, 0);
        }
    }
    mechanical_linkage(0, 1980, 3, 1);
    mechanical_linkage(0, 1980, 3, 2);
    {
        int32_t position[4] = {0}, velocity[4] = {0}, next[4], next_velocity[4], speed;
        motion_steer_follow_band_t band;
        bool linked = false;
        assert(!motion_setpoint_shape_ackermann(position, position, velocity,
            2880, 1980, FLT_MAX, 20, next, next_velocity, &speed, &band, &linked));
        assert(!motion_setpoint_shape_ackermann(position, position, velocity,
            NAN, 1980, 13611.111f, 20, next, next_velocity, &speed, &band, &linked));
    }
    if (trace_file != NULL) { fclose(trace_file); }
    printf("Samples=%u, maximum published speed=%.1f count/s, "
           "maximum velocity-state acceleration=%.1f count/s^2, "
           "maximum position-stream acceleration=%.1f count/s^2 (includes count quantization)\n",
           total_samples, maximum_speed, maximum_acceleration, maximum_published_acceleration);
    puts("All native steering progress tests passed.");
    return 0;
}
