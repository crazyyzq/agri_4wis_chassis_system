#include "motion_setpoint_shaper.h"

#include <limits.h>
#include <math.h>

#include "ecu_config.h"

static int32_t abs_delta_saturating(int32_t requested, int32_t current)
{
    int64_t delta = (int64_t)requested - (int64_t)current;
    if (delta < 0) {
        delta = -delta;
    }
    return delta > INT32_MAX ? INT32_MAX : (int32_t)delta;
}

static int32_t max_abs_error(const int32_t current[ECU_WHEEL_COUNT],
                             const int32_t requested[ECU_WHEEL_COUNT])
{
    int32_t maximum = 0;
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        int32_t error = abs_delta_saturating(requested[wheel], current[wheel]);
        if (error > maximum) {
            maximum = error;
        }
    }
    return maximum;
}

static uint32_t bounded_elapsed_ms(uint32_t elapsed_ms, uint32_t maximum_ms)
{
    if (elapsed_ms == 0U) {
        return 1U;
    }
    return elapsed_ms > maximum_ms ? maximum_ms : elapsed_ms;
}

static int32_t abs_i32_saturating(int32_t value)
{
    if (value == INT32_MIN) {
        return INT32_MAX;
    }
    return value < 0 ? -value : value;
}

static int32_t clamp_steering_velocity(int32_t velocity)
{
    if (velocity > ECU_STEER_COMMAND_TARGET_MAX_COUNTS_PER_SEC) {
        return ECU_STEER_COMMAND_TARGET_MAX_COUNTS_PER_SEC;
    }
    if (velocity < -ECU_STEER_COMMAND_TARGET_MAX_COUNTS_PER_SEC) {
        return -ECU_STEER_COMMAND_TARGET_MAX_COUNTS_PER_SEC;
    }
    return velocity;
}

/* Fixed-iteration integer square root for deterministic braking calculations.
 * The bitwise algorithm performs at most 32 iterations for a 64-bit input and
 * avoids floating point in the CAN2 realtime path.
 */
static uint32_t integer_sqrt_u64(uint64_t value)
{
    uint64_t result = 0U;
    uint64_t bit = 1ULL << 62;

    while (bit > value) {
        bit >>= 2U;
    }
    while (bit != 0U) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1U) + bit;
        } else {
            result >>= 1U;
        }
        bit >>= 2U;
    }

    return result > UINT32_MAX ? UINT32_MAX : (uint32_t)result;
}

static void copy_group(const int32_t source[ECU_WHEEL_COUNT],
                       int32_t destination[ECU_WHEEL_COUNT])
{
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        destination[wheel] = source[wheel];
    }
}

static void advance_group_by_common_step(
    const int32_t current[ECU_WHEEL_COUNT],
    const int32_t requested[ECU_WHEEL_COUNT],
    int32_t maximum_error,
    int32_t maximum_step,
    int32_t output[ECU_WHEEL_COUNT])
{
    if (maximum_error <= 0 || maximum_step >= maximum_error) {
        copy_group(requested, output);
        return;
    }

    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        int64_t error = (int64_t)requested[wheel] - (int64_t)current[wheel];
        int64_t scaled_step = (error * (int64_t)maximum_step) /
                              (int64_t)maximum_error;
        if (scaled_step == 0 && error != 0) {
            scaled_step = error > 0 ? 1 : -1;
        }
        int64_t next = (int64_t)current[wheel] + scaled_step;
        if ((error > 0 && next > requested[wheel]) ||
            (error < 0 && next < requested[wheel])) {
            next = requested[wheel];
        }
        output[wheel] = (int32_t)next;
    }
}

static motion_steer_follow_band_t select_steering_band(int32_t maximum_error,
                                                        int32_t *maximum_speed,
                                                        int32_t *maximum_accel)
{
    if (maximum_error == 0) {
        *maximum_speed = 0;
        *maximum_accel = ECU_CANOPEN_STEER_TARGET_ACCEL_FINE_COUNTS_PER_SEC2;
        return MOTION_STEER_FOLLOW_BAND_HOLD;
    }
    if (maximum_error <= ECU_CANOPEN_STEER_TARGET_ERROR_FINE_COUNTS) {
        *maximum_speed = ECU_CANOPEN_STEER_TARGET_RATE_FINE_COUNTS_PER_SEC;
        *maximum_accel = ECU_CANOPEN_STEER_TARGET_ACCEL_FINE_COUNTS_PER_SEC2;
        return MOTION_STEER_FOLLOW_BAND_FINE;
    }
    if (maximum_error <= ECU_CANOPEN_STEER_TARGET_ERROR_SMALL_COUNTS) {
        *maximum_speed = ECU_CANOPEN_STEER_TARGET_RATE_SMALL_COUNTS_PER_SEC;
        *maximum_accel = ECU_CANOPEN_STEER_TARGET_ACCEL_SMALL_COUNTS_PER_SEC2;
        return MOTION_STEER_FOLLOW_BAND_SMALL;
    }
    if (maximum_error <= ECU_CANOPEN_STEER_TARGET_ERROR_MEDIUM_COUNTS) {
        *maximum_speed = ECU_CANOPEN_STEER_TARGET_RATE_MEDIUM_COUNTS_PER_SEC;
        *maximum_accel = ECU_CANOPEN_STEER_TARGET_ACCEL_MEDIUM_COUNTS_PER_SEC2;
        return MOTION_STEER_FOLLOW_BAND_MEDIUM;
    }

    *maximum_speed = ECU_CANOPEN_STEER_TARGET_RATE_LARGE_COUNTS_PER_SEC;
    *maximum_accel = ECU_CANOPEN_STEER_TARGET_ACCEL_LARGE_COUNTS_PER_SEC2;
    return MOTION_STEER_FOLLOW_BAND_LARGE;
}

/* Divide toward -infinity, including a negative numerator. The common-speed
 * interval must be rounded inward so rounding cannot violate acceleration. */
static int64_t floor_div_positive(int64_t numerator, int32_t denominator)
{
    int64_t quotient = numerator / denominator;
    return quotient - (numerator % denominator < 0 ? 1 : 0);
}

/* Constrain ONE signed path speed by every axis's previous velocity. With
 * e_i = target_i - current_i and D = max(|e_i|), all axes use v_i=e_i*v/D.
 * Therefore every published point advances the same remaining-path fraction;
 * a small-angle axis has no independent arrival/deadband decision.
 *
 * A joystick retarget can rotate the requested four-axis vector so far that
 * no common speed preserves all four acceleration bounds. If the new path is
 * infeasible, the caller brakes the old vector AS A GROUP and retries the
 * latest request next cycle. There is no independent-axis fallback. */
static bool advance_steering_common_progress(
    const int32_t current[ECU_WHEEL_COUNT],
    const int32_t requested[ECU_WHEEL_COUNT],
    const int32_t velocity[ECU_WHEEL_COUNT],
    int32_t distance, int32_t desired_speed, int32_t acceleration,
    uint32_t dt_ms, int32_t output[ECU_WHEEL_COUNT],
    int32_t output_velocity[ECU_WHEEL_COUNT], int32_t *group_speed)
{
    if (distance <= 0) {
        return false;
    }
    int32_t velocity_step = (int32_t)((int64_t)acceleration * dt_ms / 1000);
    if (velocity_step < 1) {
        velocity_step = 1;
    }
    int64_t lower = -ECU_STEER_MAX_POSITION_COUNTS_PER_SEC;
    int64_t upper = ECU_STEER_MAX_POSITION_COUNTS_PER_SEC;
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        int64_t error = (int64_t)requested[wheel] - current[wheel];
        int64_t previous = velocity[wheel];
        if (error == 0) {
            if (previous > velocity_step || previous < -velocity_step) {
                return false;
            }
            continue;
        }
        if (error < 0) {
            error = -error;
            previous = -previous;
        }
        /* Steering travel is bounded to +/- the configured position limit. */
        int32_t divisor = (int32_t)error;
        int64_t axis_lower = -floor_div_positive(
            -(previous - velocity_step) * distance, divisor);
        int64_t axis_upper = floor_div_positive(
            (previous + velocity_step) * distance, divisor);
        if (axis_lower > lower) {
            lower = axis_lower;
        }
        if (axis_upper < upper) {
            upper = axis_upper;
        }
    }
    if (lower > upper) {
        return false;
    }
    int64_t speed = desired_speed;
    if (speed < lower) {
        speed = lower;
    } else if (speed > upper) {
        speed = upper;
    }
    int64_t step = speed * dt_ms / 1000;
    /* Preserve sub-count progress without a large final deadband snap. One
     * count is the position interface resolution; a positive tiny path speed
     * must not truncate to zero forever at the end of the trajectory. */
    if (step == 0 && speed > 0) {
        step = 1;
    }
    if (step > distance) {
        /* A suddenly closer joystick target needs the velocity-continuous
         * retarget path; never clip just one axis onto that new endpoint. */
        return false;
    }
    *group_speed = 0;
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        int64_t error = (int64_t)requested[wheel] - current[wheel];
        int64_t next = current[wheel] + error * step / distance;
        if (next > ECU_CANOPEN_STEER_MAX_POSITION_COUNTS ||
            next < -ECU_CANOPEN_STEER_MAX_POSITION_COUNTS) {
            return false;
        }
        output[wheel] = (int32_t)next;
        output_velocity[wheel] = (int32_t)(error * speed / distance);
        int32_t magnitude = abs_i32_saturating(output_velocity[wheel]);
        if (magnitude > *group_speed) {
            *group_speed = magnitude;
        }
    }
    return true;
}

bool motion_setpoint_shape_steering_group(
    const int32_t current_counts[ECU_WHEEL_COUNT],
    const int32_t requested_counts[ECU_WHEEL_COUNT],
    const int32_t current_velocity_counts_per_sec[ECU_WHEEL_COUNT],
    uint32_t elapsed_ms,
    int32_t output_counts[ECU_WHEEL_COUNT],
    int32_t output_velocity_counts_per_sec[ECU_WHEEL_COUNT],
    int32_t *output_group_speed_counts_per_sec,
    motion_steer_follow_band_t *output_band)
{
    if (current_counts == 0 || requested_counts == 0 ||
        current_velocity_counts_per_sec == 0 || output_counts == 0 ||
        output_velocity_counts_per_sec == 0 ||
        output_group_speed_counts_per_sec == 0 || output_band == 0) {
        return false;
    }
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        if (current_counts[wheel] > ECU_CANOPEN_STEER_MAX_POSITION_COUNTS ||
            current_counts[wheel] < -ECU_CANOPEN_STEER_MAX_POSITION_COUNTS ||
            requested_counts[wheel] > ECU_CANOPEN_STEER_MAX_POSITION_COUNTS ||
            requested_counts[wheel] < -ECU_CANOPEN_STEER_MAX_POSITION_COUNTS) {
            return false;
        }
    }

    int32_t maximum_error = max_abs_error(current_counts, requested_counts);
    int32_t band_speed = 0;
    int32_t band_accel = 0;
    motion_steer_follow_band_t band =
        select_steering_band(maximum_error, &band_speed, &band_accel);
    *output_band = band;

    uint32_t dt_ms = bounded_elapsed_ms(
        elapsed_ms, ECU_CANOPEN_STEER_SHAPER_MAX_ELAPSED_MS);

    /* A trajectory that outruns the drive is only synchronized on paper:
     * short-travel motors arrive while long-travel motors are still catching
     * up. Respect both the motor ceiling and the verified 6081/6083/6084. */
    if (band_speed > ECU_STEER_MAX_POSITION_COUNTS_PER_SEC) {
        band_speed = ECU_STEER_MAX_POSITION_COUNTS_PER_SEC;
    }
    if (band_speed > ECU_STEER_PROFILE_VELOCITY_UNITS / 10) {
        band_speed = ECU_STEER_PROFILE_VELOCITY_UNITS / 10;
    }
    if (band_accel > ECU_STEER_PROFILE_ACCEL_COUNTS_PER_SEC2) {
        band_accel = ECU_STEER_PROFILE_ACCEL_COUNTS_PER_SEC2;
    }
    int32_t deceleration = ECU_CANOPEN_STEER_TARGET_DECEL_COUNTS_PER_SEC2;
    if (deceleration > ECU_STEER_PROFILE_DECEL_COUNTS_PER_SEC2) {
        deceleration = ECU_STEER_PROFILE_DECEL_COUNTS_PER_SEC2;
    }

    /* The discrete band sets the allowed cruise speed. The braking envelope
     * sqrt(2*a*distance) then lowers that request continuously near the target.
     * This prevents a high-speed final snap without the stop/restart cycles
     * produced by a binary "brake now" decision.
     */
    int32_t desired_group_speed = 0;
    if (band != MOTION_STEER_FOLLOW_BAND_HOLD) {
        /* Include one full publication interval in the stopping distance.
         * sqrt((a*dt)^2+2*a*d)-a*dt avoids a final high-speed target clamp. */
        uint64_t interval_speed = (uint64_t)deceleration * dt_ms / 1000U;
        uint64_t braking_term = interval_speed * interval_speed +
            2ULL * (uint64_t)deceleration * (uint32_t)maximum_error;
        uint32_t braking_speed =
            integer_sqrt_u64(braking_term) - (uint32_t)interval_speed;
        desired_group_speed = braking_speed < (uint32_t)band_speed ?
            (int32_t)braking_speed : band_speed;
    }

    int32_t current_group_speed = 0;
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        int32_t magnitude = abs_i32_saturating(
            clamp_steering_velocity(current_velocity_counts_per_sec[wheel]));
        if (magnitude > current_group_speed) {
            current_group_speed = magnitude;
        }
    }

    bool group_settled =
        maximum_error <= 1 &&
        current_group_speed <= ECU_CANOPEN_STEER_TARGET_VELOCITY_SETTLE_COUNTS_PER_SEC;
    if (group_settled) {
        copy_group(requested_counts, output_counts);
        for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
            output_velocity_counts_per_sec[wheel] = 0;
        }
        *output_group_speed_counts_per_sec = 0;
        return true;
    }
    int32_t common_accel = band_accel < deceleration ? band_accel : deceleration;
    if (advance_steering_common_progress(
            current_counts, requested_counts, current_velocity_counts_per_sec,
            maximum_error, desired_group_speed, common_accel, dt_ms,
            output_counts, output_velocity_counts_per_sec,
            output_group_speed_counts_per_sec)) {
        return true;
    }

    /* A new path may be incompatible with the current four-axis velocity.
     * Brake along the OLD path with one shared scale, preserving the coupling
     * during the transition. Retry the newest request next cycle, as soon as
     * it is feasible; do not wait for target arrival or process axes in turn.
     * No axis is clipped to its new endpoint while the others keep coasting.
     * Progress relative to an abruptly changed endpoint is not defined by the
     * old path: this transition preserves velocity continuity, not an instant
     * change to the new wheel-distance ratio.
     */
    int32_t brake_accel = ECU_CANOPEN_STEER_TARGET_REVERSAL_DECEL_COUNTS_PER_SEC2;
    if (brake_accel > deceleration) {
        brake_accel = deceleration;
    }
    int32_t speed_step = (int32_t)((int64_t)brake_accel * dt_ms / 1000);
    if (speed_step < 1) {
        speed_step = 1;
    }
    int32_t next_group_speed = current_group_speed > speed_step ?
        current_group_speed - speed_step : 0;
    /* Use the same end-of-interval integration as the new-path branch.
     * Switching between Euler and trapezoidal integration here creates a
     * half-acceleration velocity jump in the actual published positions. */
    int64_t common_step = (int64_t)next_group_speed * dt_ms / 1000;

    /* At a hard travel boundary the whole vector is clipped together. Normal
     * target following brakes before arrival; this guard also covers an
     * inherited outward velocity at a limit after a mode switch. */
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        int32_t velocity =
            clamp_steering_velocity(current_velocity_counts_per_sec[wheel]);
        if (velocity == 0) {
            continue;
        }
        int64_t remaining = velocity > 0 ?
            (int64_t)ECU_CANOPEN_STEER_MAX_POSITION_COUNTS - current_counts[wheel] :
            (int64_t)ECU_CANOPEN_STEER_MAX_POSITION_COUNTS + current_counts[wheel];
        int64_t allowed_step = remaining * current_group_speed /
                               abs_i32_saturating(velocity);
        if (common_step > allowed_step) {
            common_step = allowed_step;
            next_group_speed = 0;
        }
    }
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        int32_t velocity =
            clamp_steering_velocity(current_velocity_counts_per_sec[wheel]);
        output_counts[wheel] = current_counts[wheel] + (current_group_speed == 0 ?
            0 : (int32_t)((int64_t)velocity * common_step / current_group_speed));
        output_velocity_counts_per_sec[wheel] = current_group_speed == 0 ?
            0 : (int32_t)((int64_t)velocity * next_group_speed / current_group_speed);
    }
    *output_group_speed_counts_per_sec = next_group_speed;
    return true;
}

/* Inner steering angle is a monotonic rack coordinate. Outer angle follows
 * cot(outer) = cot(inner) + 2*track/wheelbase, rear wheels are opposite.
 * This is the same symmetric four-wheel Ackermann geometry as kinematics,
 * including reverse Ackermann after its frame-sign conversion upstream. */
static void ackermann_rack_positions(float rack, float ratio, float counts_rad,
                                      int32_t output[ECU_WHEEL_COUNT])
{
    float inner = fabsf(rack) / counts_rad;
    float outer = atan2f(sinf(inner), cosf(inner) + ratio * sinf(inner));
    int32_t inside = (int32_t)lroundf(rack);
    int32_t outside = (int32_t)lroundf(copysignf(outer * counts_rad, rack));
    output[0] = rack >= 0.0f ? outside : inside;
    output[1] = rack >= 0.0f ? inside : outside;
    output[2] = -output[1];
    output[3] = -output[0];
}

bool motion_setpoint_shape_ackermann(
    const int32_t current[ECU_WHEEL_COUNT],
    const int32_t requested[ECU_WHEEL_COUNT],
    const int32_t velocity[ECU_WHEEL_COUNT],
    float wheelbase_mm, float track_width_mm, float counts_per_degree,
    uint32_t elapsed_ms, int32_t output[ECU_WHEEL_COUNT],
    int32_t output_velocity[ECU_WHEEL_COUNT], int32_t *group_speed,
    motion_steer_follow_band_t *band, bool *linked)
{
    if (!current || !requested || !velocity || !output || !output_velocity ||
        !group_speed || !band || !linked || !isfinite(wheelbase_mm) ||
        !isfinite(track_width_mm) || !isfinite(counts_per_degree) ||
        wheelbase_mm < ECU_VEHICLE_WHEELBASE_MIN_MM ||
        wheelbase_mm > ECU_VEHICLE_WHEELBASE_MAX_MM ||
        track_width_mm < ECU_VEHICLE_TRACK_WIDTH_MIN_MM ||
        track_width_mm > ECU_VEHICLE_TRACK_WIDTH_MAX_MM || counts_per_degree <= 0.0f) {
        return false;
    }
    *linked = false;
    for (unsigned i = 0; i < ECU_WHEEL_COUNT; ++i) {
        if (abs_i32_saturating(current[i]) > ECU_CANOPEN_STEER_MAX_POSITION_COUNTS ||
            abs_i32_saturating(requested[i]) > ECU_CANOPEN_STEER_MAX_POSITION_COUNTS) {
            return false;
        }
    }
    if (counts_per_degree * 90.0f < ECU_CANOPEN_STEER_MAX_POSITION_COUNTS - 1.0f) {
        return false;
    }
    /* Near center, count quantization can make inner/outer positions equal
     * while their velocities differ. Determine the physical inner wheel from
     * turn sign, never from an absolute-position tie. */
    unsigned master = (int64_t)current[0] + current[1] >= 0 ? 1U : 0U;
    unsigned target_master = (int64_t)requested[0] + requested[1] >= 0 ? 1U : 0U;
    float ratio = 2.0f * track_width_mm / wheelbase_mm;
    float counts_rad = counts_per_degree * (180.0f / 3.14159265358979323846f);
    if (!isfinite(counts_rad)) {
        return false;
    }
    int32_t expected[4], target_expected[4];
    ackermann_rack_positions((float)current[master], ratio, counts_rad, expected);
    ackermann_rack_positions((float)requested[target_master], ratio, counts_rad, target_expected);
    for (unsigned i = 0; i < ECU_WHEEL_COUNT; ++i) {
        if (abs_delta_saturating(expected[i], current[i]) > 2 ||
            abs_delta_saturating(target_expected[i], requested[i]) > 2) {
            /* Never project crab/spin or a measured startup posture onto a
             * different steering angle in one tick. Capture is explicit. */
            return motion_setpoint_shape_steering_group(current, requested, velocity,
                elapsed_ms, output, output_velocity, group_speed, band);
        }
    }
    int32_t rack_current = current[master];
    int32_t rack_target = requested[target_master];
    int32_t rack_velocity = velocity[master];
    /* Position alignment alone is insufficient at a mode/capture boundary.
     * A previous non-Ackermann trajectory may pass through the same position
     * with incompatible per-axis velocities. Projecting those velocities
     * onto the rack would instantly reverse an axle. Join only after both
     * position and tangent velocity agree; otherwise brake/capture as a group.
     */
    float current_inner = fabsf((float)rack_current) / counts_rad;
    float current_denominator = 1.0f + ratio * sinf(2.0f * current_inner) +
        ratio * ratio * sinf(current_inner) * sinf(current_inner);
    int32_t outer_velocity = (int32_t)lroundf(rack_velocity / current_denominator);
    int32_t tangent[4];
    tangent[0] = rack_current >= 0 ? outer_velocity : rack_velocity;
    tangent[1] = rack_current >= 0 ? rack_velocity : outer_velocity;
    tangent[2] = -tangent[1];
    tangent[3] = -tangent[0];
    for (unsigned i = 0; i < ECU_WHEEL_COUNT; ++i) {
        if (abs_delta_saturating(tangent[i], velocity[i]) > 2) {
            return motion_setpoint_shape_steering_group(current, requested, velocity,
                elapsed_ms, output, output_velocity, group_speed, band);
        }
    }
    uint32_t dt = bounded_elapsed_ms(elapsed_ms, ECU_CANOPEN_STEER_SHAPER_MAX_ELAPSED_MS);
    int64_t error = (int64_t)rack_target - rack_current;

    /* Reserve half of physical acceleration for the nonlinear outer linkage:
     * theta_outer'' = f' * rack_accel + f'' * rack_speed^2.
     * |f'|<=1 and |f''|<=(2*b+b*b)/counts_rad over +/-90 degrees.
     * This bounds ALL wheel accelerations, not only the virtual rack. */
    float accel = (float)(ECU_STEER_PROFILE_ACCEL_COUNTS_PER_SEC2 <
                          ECU_STEER_PROFILE_DECEL_COUNTS_PER_SEC2 ?
                          ECU_STEER_PROFILE_ACCEL_COUNTS_PER_SEC2 :
                          ECU_STEER_PROFILE_DECEL_COUNTS_PER_SEC2) * 0.5f;
    float hessian_bound = (2.0f * ratio + ratio * ratio) / counts_rad;
    float speed_limit = sqrtf(accel / hessian_bound);
    if (speed_limit > ECU_STEER_MAX_POSITION_COUNTS_PER_SEC) {
        speed_limit = ECU_STEER_MAX_POSITION_COUNTS_PER_SEC;
    }
    if (speed_limit > ECU_STEER_PROFILE_VELOCITY_UNITS / 10.0f) {
        speed_limit = ECU_STEER_PROFILE_VELOCITY_UNITS / 10.0f;
    }
    float interval_speed = accel * dt * 0.001f;
    float stopping_speed = sqrtf(interval_speed * interval_speed +
                                 2.0f * accel * fabsf((float)error)) - interval_speed;
    float desired = fminf(speed_limit, stopping_speed);
    if (error < 0) { desired = -desired; }
    float next_velocity = fmaxf(rack_velocity - interval_speed,
                                fminf(rack_velocity + interval_speed, desired));
    float step = next_velocity * dt * 0.001f;
    float rack_next = rack_current + step;
    /* Preserve velocity on a moving retarget. Do not clip to the new target
     * independently; the whole linkage can coast before reversing. */
    if (fabsf((float)error) <= 1.0f && fabsf(next_velocity) <= 1.0f) {
        rack_next = (float)rack_target;
        next_velocity = 0.0f;
    } else if (fabsf(step) < 1.0f && error != 0 &&
               ((error > 0 && next_velocity > 0) || (error < 0 && next_velocity < 0))) {
        rack_next = rack_current + (error > 0 ? 1.0f : -1.0f);
    }
    if (rack_next > ECU_CANOPEN_STEER_MAX_POSITION_COUNTS ||
        rack_next < -ECU_CANOPEN_STEER_MAX_POSITION_COUNTS) {
        rack_next = fmaxf(-ECU_CANOPEN_STEER_MAX_POSITION_COUNTS,
                         fminf(ECU_CANOPEN_STEER_MAX_POSITION_COUNTS, rack_next));
        next_velocity = 0.0f;
    }
    ackermann_rack_positions(rack_next, ratio, counts_rad, output);
    float inner = fabsf(rack_next) / counts_rad;
    float denominator = 1.0f + ratio * sinf(2.0f * inner) +
                        ratio * ratio * sinf(inner) * sinf(inner);
    int32_t inside_velocity = (int32_t)lroundf(next_velocity);
    int32_t outside_velocity = (int32_t)lroundf(next_velocity / denominator);
    output_velocity[0] = rack_next >= 0 ? outside_velocity : inside_velocity;
    output_velocity[1] = rack_next >= 0 ? inside_velocity : outside_velocity;
    output_velocity[2] = -output_velocity[1];
    output_velocity[3] = -output_velocity[0];
    *group_speed = abs_i32_saturating(inside_velocity);
    *band = error == 0 && *group_speed == 0 ? MOTION_STEER_FOLLOW_BAND_HOLD :
                                            MOTION_STEER_FOLLOW_BAND_LARGE;
    *linked = true;
    return true;
}

static bool group_requests_reversal(
    const int32_t current[ECU_WHEEL_COUNT],
    const int32_t requested[ECU_WHEEL_COUNT])
{
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        if ((current[wheel] > ECU_CANOPEN_DRIVE_COMMAND_ZERO_DEADBAND_UNITS &&
             requested[wheel] < -ECU_CANOPEN_DRIVE_COMMAND_ZERO_DEADBAND_UNITS) ||
            (current[wheel] < -ECU_CANOPEN_DRIVE_COMMAND_ZERO_DEADBAND_UNITS &&
             requested[wheel] > ECU_CANOPEN_DRIVE_COMMAND_ZERO_DEADBAND_UNITS)) {
            return true;
        }
    }
    return false;
}

static int32_t select_drive_accel(int32_t maximum_error, bool reversing)
{
    if (reversing) {
        return ECU_CANOPEN_DRIVE_ACCEL_REVERSAL_UNITS_PER_SEC;
    }
    if (maximum_error <= ECU_CANOPEN_DRIVE_ERROR_SMALL_UNITS) {
        return ECU_CANOPEN_DRIVE_ACCEL_SMALL_UNITS_PER_SEC;
    }
    if (maximum_error <= ECU_CANOPEN_DRIVE_ERROR_MEDIUM_UNITS) {
        return ECU_CANOPEN_DRIVE_ACCEL_MEDIUM_UNITS_PER_SEC;
    }
    return ECU_CANOPEN_DRIVE_ACCEL_LARGE_UNITS_PER_SEC;
}

bool motion_setpoint_shape_drive_group(
    const int32_t current_velocity_units[ECU_WHEEL_COUNT],
    const int32_t requested_velocity_units[ECU_WHEEL_COUNT],
    uint32_t elapsed_ms,
    int32_t output_velocity_units[ECU_WHEEL_COUNT],
    bool *reversal_through_zero)
{
    if (current_velocity_units == 0 || requested_velocity_units == 0 ||
        output_velocity_units == 0 || reversal_through_zero == 0) {
        return false;
    }

    int32_t effective_requested[ECU_WHEEL_COUNT];
    bool reversing = group_requests_reversal(current_velocity_units,
                                             requested_velocity_units);
    *reversal_through_zero = reversing;
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        if (reversing) {
            effective_requested[wheel] = 0;
        } else {
            effective_requested[wheel] = requested_velocity_units[wheel];
        }
    }

    int32_t maximum_error = max_abs_error(current_velocity_units,
                                          effective_requested);
    if (maximum_error == 0) {
        copy_group(effective_requested, output_velocity_units);
        return true;
    }

    uint32_t dt_ms = bounded_elapsed_ms(elapsed_ms,
                                        ECU_CANOPEN_DRIVE_PDO_PERIOD_MS * 2U);
    int32_t accel = select_drive_accel(maximum_error, reversing);
    int32_t maximum_step =
        (int32_t)(((int64_t)accel * (int64_t)dt_ms) / 1000LL);
    if (maximum_step < ECU_CANOPEN_DRIVE_RAMP_MIN_STEP_UNITS) {
        maximum_step = ECU_CANOPEN_DRIVE_RAMP_MIN_STEP_UNITS;
    }
    advance_group_by_common_step(current_velocity_units,
                                 effective_requested,
                                 maximum_error,
                                 maximum_step,
                                 output_velocity_units);
    return true;
}

bool motion_setpoint_shape_drive_current_group(
    const int16_t current_10ma[ECU_WHEEL_COUNT],
    const int16_t requested_10ma[ECU_WHEEL_COUNT],
    uint32_t elapsed_ms,
    int16_t output_10ma[ECU_WHEEL_COUNT])
{
    if (current_10ma == 0 || requested_10ma == 0 || output_10ma == 0) {
        return false;
    }

    uint32_t dt_ms = bounded_elapsed_ms(elapsed_ms,
                                        ECU_CANOPEN_DRIVE_PDO_PERIOD_MS * 2U);
    int32_t maximum_step =
        (int32_t)(((int64_t)ECU_TRACK_ASSIST_CURRENT_SLEW_10MA_PER_SEC *
                   (int64_t)dt_ms) / 1000LL);
    if (maximum_step < 1) {
        maximum_step = 1;
    }

    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        int32_t current = current_10ma[wheel];
        int32_t requested = requested_10ma[wheel];
        int32_t current_abs = current < 0 ? -current : current;
        int32_t requested_abs = requested < 0 ? -requested : requested;
        bool same_nonzero_sign =
            (current > 0 && requested > 0) ||
            (current < 0 && requested < 0);

        /* Torque reduction, zero and reversal are safety-relevant and must not
         * wait for the comfort ramp. */
        if (!same_nonzero_sign || requested_abs <= current_abs) {
            output_10ma[wheel] = (int16_t)requested;
            continue;
        }

        int32_t delta = requested - current;
        if (delta > maximum_step) {
            delta = maximum_step;
        } else if (delta < -maximum_step) {
            delta = -maximum_step;
        }
        output_10ma[wheel] = (int16_t)(current + delta);
    }
    return true;
}
