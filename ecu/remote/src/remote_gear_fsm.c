#include "remote_gear_fsm.h"

static ecu_gear_request_t gear_from_position(remote_position_t position)
{
    if (position == REMOTE_POS_LOW) return ECU_GEAR_REQUEST_R;
    if (position == REMOTE_POS_HIGH) return ECU_GEAR_REQUEST_D;
    return ECU_GEAR_REQUEST_P;
}

static bool gear_request_matches_active_drive(const remote_gear_fsm_t *fsm)
{
    return fsm != 0 &&
           fsm->requested_gear != ECU_GEAR_REQUEST_P &&
           fsm->active_gear == fsm->requested_gear;
}

static remote_gear_state_t drive_state_from_gear(ecu_gear_request_t gear)
{
    return gear == ECU_GEAR_REQUEST_D ? GEAR_STATE_DRIVE_D : GEAR_STATE_DRIVE_R;
}

void remote_gear_fsm_init(remote_gear_fsm_t *fsm)
{
    if (fsm == 0) {
        return;
    }
    fsm->state = GEAR_STATE_PARKED_BRAKED;
    fsm->requested_gear = ECU_GEAR_REQUEST_P;
    fsm->active_gear = ECU_GEAR_REQUEST_P;
    fsm->request_rejected = false;
    fsm->diagnostic = DIAG_OK;
}

void remote_gear_fsm_update(remote_gear_fsm_t *fsm,
                            const remote_input_snapshot_t *input,
                            const remote_preconditions_t *preconditions)
{
    if (fsm == 0 || input == 0 || preconditions == 0) {
        return;
    }
    fsm->request_rejected = false;
    fsm->requested_gear = gear_from_position(input->gear);

    /* After a rejected shift, stopping with the selector still in D/R must
     * not engage that gear automatically. Only a fresh physical P counts;
     * neither an invalid switch sample nor HOME's software park is an ack.
     */
    if (fsm->state == GEAR_STATE_SHIFT_REJECTED &&
        (input->gear != REMOTE_POS_CENTER || !preconditions->link_online ||
         input->sbus_sample_repeated || input->traction_quality != REMOTE_TRACTION_NORMAL)) {
        fsm->request_rejected = true;
        return;
    }

    if (preconditions->adjustment_active) {
        /* HOME-center adjustment uses the physical three-position gear switch
         * as a hydraulic direction selector for suspension service.  Keep the
         * real driving gear parked regardless of D/P/R switch position.
         */
        fsm->state = GEAR_STATE_TRACK_COMPLIANT;
        fsm->active_gear = ECU_GEAR_REQUEST_P;
        fsm->diagnostic = DIAG_OK;
        return;
    }
    if (fsm->requested_gear == ECU_GEAR_REQUEST_P) {
        fsm->state = preconditions->zero_speed ? GEAR_STATE_PARKED_BRAKED : GEAR_STATE_STOPPING;
        fsm->active_gear = ECU_GEAR_REQUEST_P;
        fsm->diagnostic = DIAG_OK;
        return;
    }

    if (gear_request_matches_active_drive(fsm)) {
        /* Entry guards below are for shifting from P into D/R only.  Once the
         * requested drive gear is already active, the operator is allowed to
         * raise the throttle; otherwise the FSM would immediately fall back to
         * ARM_D/ARM_R on the first non-zero speed command.
         */
        fsm->state = drive_state_from_gear(fsm->active_gear);
        fsm->diagnostic = DIAG_OK;
        return;
    }

    if (!preconditions->zero_speed || fsm->active_gear != ECU_GEAR_REQUEST_P) {
        /* The arbiter consumes active_gear, not the rejection diagnostic.
         * Withdraw the previous direction through the normal P stop path.
         */
        fsm->active_gear = ECU_GEAR_REQUEST_P;
        fsm->state = GEAR_STATE_SHIFT_REJECTED;
        fsm->request_rejected = true;
        fsm->diagnostic = preconditions->zero_speed ? DIAG_REJECT_NOT_PARKED :
                                                     DIAG_REJECT_DRIVE_REVERSE_WHILE_MOVING;
        return;
    }
    if (!preconditions->throttle_low) {
        fsm->state = fsm->requested_gear == ECU_GEAR_REQUEST_D ? GEAR_STATE_ARM_D : GEAR_STATE_ARM_R;
        fsm->active_gear = ECU_GEAR_REQUEST_P;
        fsm->diagnostic = DIAG_REJECT_THROTTLE_NOT_LOW;
        return;
    }
    fsm->active_gear = fsm->requested_gear;
    fsm->state = drive_state_from_gear(fsm->active_gear);
    fsm->diagnostic = DIAG_OK;
}

remote_gear_state_t remote_gear_fsm_get_state(const remote_gear_fsm_t *fsm)
{
    return fsm != 0 ? fsm->state : GEAR_STATE_SHIFT_REJECTED;
}
