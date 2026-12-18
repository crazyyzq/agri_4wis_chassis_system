#include "safety_manager.h"

/* Call after the measured HV state has been attached to the final command.
 * A held control cannot restart a lost adjustment session. Apply the same
 * decision to CAN2 track presteering/assist and CAN3 lift/pump/valves before
 * publishing either mailbox. Normal driving is outside this interlock. */
void safety_manager_guard_adjustment(bool *neutral_seen,
                                     const remote_control_request_t *remote,
                                     vehicle_actuator_command_t *command)
{
    if (!command->steer_zero_calibration_domain_active) {
        *neutral_seen = false;
        return;
    }
    if (command->source != COMMAND_SOURCE_REMOTE || !command->high_voltage_enable ||
        command->high_voltage_disable_request || !command->high_voltage_feedback_ready ||
        command->steer_zero_calibration_request || remote->adjust_state == ADJUST_STATE_ABORTED) {
        *neutral_seen = false;
    } else if (remote->fresh_adjust_neutral) {
        *neutral_seen = true;
    }
    if (*neutral_seen) {
        return;
    }

    command->lift_request = VEHICLE_LIFT_REQUEST_SAFE_STOP;
    command->height_rate_mm_s = 0.0f;
    command->target_height_mm = 0.0f;
    command->hydraulic_enable = false;
    command->hydraulic_valve_mask = 0U;
    command->track_rate_mm_s = 0.0f;
    command->track_assist_requested = false;
    command->track_assist_active = false;
    command->brake_release = false;
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        command->target_steer_deg[wheel] = 0.0f;
        command->track_assist_current_10ma[wheel] = 0;
    }
}

void safety_manager_apply(const vehicle_safety_snapshot_t *safety,
                          vehicle_actuator_command_t *command)
{
    if (safety == 0 || command == 0) {
        return;
    }

    bool brake_release_allowed = safety->brake_release_allowed &&
                                 !safety->a_class_fault &&
                                 !safety->estop_latched &&
                                 !safety->sbus_failsafe &&
                                 !safety->shutdown_protect_active;

    if (safety->a_class_fault || safety->estop_latched ||
        safety->sbus_failsafe || safety->controlled_stop_active ||
        safety->shutdown_protect_active) {
        command->source = COMMAND_SOURCE_SAFETY;
        command->target_speed_mps = 0.0f;
        for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
            command->target_wheel_speed_mps[wheel] = 0.0f;
            command->track_assist_current_10ma[wheel] = 0;
        }
        command->height_rate_mm_s = 0.0f;
        command->lift_request = VEHICLE_LIFT_REQUEST_SAFE_STOP;
        command->track_rate_mm_s = 0.0f;
        command->hydraulic_enable = false;
        command->high_voltage_enable = false;
        command->hydraulic_valve_mask = 0U;
        command->track_assist_requested = false;
        command->track_assist_active = false;
        command->horn_on = false;
        command->steer_commission_interlock_ok = false;
        command->steer_commission_steering_neutral = false;
        command->diagnostic = safety->primary_diag;
    }

    if (!brake_release_allowed) {
        command->brake_release = false;
    }
}
