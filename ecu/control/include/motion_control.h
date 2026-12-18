#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H

#include "vehicle_types.h"

typedef struct {
    float max_speed_mps;
    float max_steer_deg;
    float wheelbase_mm;
    float track_width_mm;
    /* Otherwise the input is the signed vehicle-center speed. */
    bool speed_at_fastest_wheel;
} motion_control_limits_t;

void motion_control_build_candidate(ecu_motion_mode_t mode,
                                    float speed_mps,
                                    float steer_input_deg,
                                    const motion_control_limits_t *limits,
                                    vehicle_actuator_command_t *out);

#endif /* MOTION_CONTROL_H */
