/* Coherent CAN2 motion setpoint shaping.
 *
 * These helpers operate on complete four-axis vectors. They own no hardware,
 * RTOS object, CAN queue, or safety policy. The CAN2 motion task supplies the
 * latest coherent request and remains the sole owner of PDO transmission.
 */
#ifndef MOTION_SETPOINT_SHAPER_H
#define MOTION_SETPOINT_SHAPER_H

#include <stdbool.h>
#include <stdint.h>

#include "ecu_types.h"

typedef enum {
    MOTION_STEER_FOLLOW_BAND_HOLD = 0,
    MOTION_STEER_FOLLOW_BAND_FINE,
    MOTION_STEER_FOLLOW_BAND_SMALL,
    MOTION_STEER_FOLLOW_BAND_MEDIUM,
    MOTION_STEER_FOLLOW_BAND_LARGE,
} motion_steer_follow_band_t;

/* One virtual inner-wheel rack coordinate determines all four wheel angles.
 * During capture from a non-Ackermann posture the group shaper is used until
 * the commanded vector lies on the linkage. linked reports that boundary;
 * callers must not claim geometric coupling during posture capture. */
bool motion_setpoint_shape_ackermann(
    const int32_t current[ECU_WHEEL_COUNT],
    const int32_t requested[ECU_WHEEL_COUNT],
    const int32_t velocity[ECU_WHEEL_COUNT],
    float wheelbase_mm, float track_width_mm, float counts_per_degree,
    uint32_t elapsed_ms, int32_t output[ECU_WHEEL_COUNT],
    int32_t output_velocity[ECU_WHEEL_COUNT], int32_t *group_speed,
    motion_steer_follow_band_t *band, bool *linked);

/* Advance one coherent four-steering-axis position vector.
 *
 * All position and velocity values use Node5..8 encoder position counts:
 *   position: count
 *   velocity: signed count/s for each axis
 *   group_speed: maximum absolute axis velocity, for diagnostics
 *
 * One coherent requested vector is consumed and one coherent output vector is
 * produced per call. A shared signed path speed advances every remaining
 * distance by the same fraction, including acceleration, braking and final
 * group settling. Limits are capped by the physical drive profile so short
 * axes cannot run ahead merely because long axes are profile-limited.
 * If a new joystick vector cannot preserve that proportion within the saved
 * per-axis acceleration bounds, brake the old vector with one shared scale
 * before resuming proportional progress. Never restart from rest on each
 * sample. `elapsed_ms` is bounded internally so a delayed scheduler tick cannot
 * create one large target jump. This is commanded synchronization; TPDO actual
 * positions are still needed to assess loaded mechanical tracking error.
 */
bool motion_setpoint_shape_steering_group(
    const int32_t current_counts[ECU_WHEEL_COUNT],
    const int32_t requested_counts[ECU_WHEEL_COUNT],
    const int32_t current_velocity_counts_per_sec[ECU_WHEEL_COUNT],
    uint32_t elapsed_ms,
    int32_t output_counts[ECU_WHEEL_COUNT],
    int32_t output_velocity_counts_per_sec[ECU_WHEEL_COUNT],
    int32_t *output_group_speed_counts_per_sec,
    motion_steer_follow_band_t *output_band);

/* Advance one coherent four-drive-axis velocity vector.
 *
 * Values use the saved target-velocity contract (0.1 encoder-count/s). If any active
 * axis requests the opposite sign, `reversal_through_zero` is set and the
 * complete vector is first ramped to zero. The opposite command starts only
 * after that coherent zero vector has been reached.
 */
bool motion_setpoint_shape_drive_group(
    const int32_t current_velocity_units[ECU_WHEEL_COUNT],
    const int32_t requested_velocity_units[ECU_WHEEL_COUNT],
    uint32_t elapsed_ms,
    int32_t output_velocity_units[ECU_WHEEL_COUNT],
    bool *reversal_through_zero);

/* Slew one coherent four-drive-axis current vector.
 *
 * Units are 10 mA.  Increasing torque is rate-limited; reducing magnitude,
 * crossing zero, or removing assist is immediate so a safety/overspeed gate
 * cannot leave stale torque active.
 */
bool motion_setpoint_shape_drive_current_group(
    const int16_t current_10ma[ECU_WHEEL_COUNT],
    const int16_t requested_10ma[ECU_WHEEL_COUNT],
    uint32_t elapsed_ms,
    int16_t output_10ma[ECU_WHEEL_COUNT]);

#endif /* MOTION_SETPOINT_SHAPER_H */
