#include "can2_stop.h"

#include "ecu_config.h"
#include "ecu_time.h"

/* BC statusword: bit 6 stopped, bit 14 running. 0x1670 indicates disabled;
 * neither Quick Stop Active nor a fault is a successful disable. */
#define BC_STOP_STATE_MASK     ((uint16_t)0x404FU)
#define BC_STOP_STATE_DISABLED ((uint16_t)0x0040U)

/* Invalidate only the transmission evidence. Never forget which PDOs were
 * in use, a calibration interruption, or the command that lost authority. */
void can2_stop_require_overwrite(can2_stop_state_t *stop, uint32_t now_ms)
{
    stop->phase = CAN2_STOP_OVERWRITE;
    stop->group = 0U;
    stop->awaiting_nodes = UINT8_MAX;
    stop->last_attempt_ms = now_ms - ECU_CANOPEN_DRIVE_PDO_PERIOD_MS;
}

static bool disabled_and_stationary(const canopen_node_feedback_t *feedback,
                                    uint32_t completed_ms,
                                    uint32_t now_ms)
{
    /* Some controllers need an actual 6041 readback for Node8. The read
     * must have started after the stop, not merely replied afterwards. */
    bool status_new = (feedback->tpdo1_valid && feedback->tpdo1_fresh &&
                       (int32_t)(feedback->last_tpdo1_ms - completed_ms) > 0) ||
                      (feedback->statusword_from_sdo &&
                       (int32_t)(feedback->statusword_sdo_ms - completed_ms) > 0);
    return status_new && feedback->fault_latched == 0U &&
           (feedback->statusword & BC_STOP_STATE_MASK) == BC_STOP_STATE_DISABLED &&
           feedback->tpdo0_valid && feedback->feedback_fresh &&
           (int32_t)(feedback->last_tpdo0_ms - completed_ms) > 0 &&
           (uint32_t)(now_ms - feedback->last_tpdo0_ms) <=
               ECU_STEER_REMOTE_COMMISSION_POST_COMMAND_TPDO_TIMEOUT_MS &&
           feedback->actual_velocity_units >= -ECU_CAN2_ZERO_SPEED_VELOCITY_UNITS &&
           feedback->actual_velocity_units <= ECU_CAN2_ZERO_SPEED_VELOCITY_UNITS;
}

/* NMT starts PDO communication, not CiA-402 motion. A drive that booted
 * before the ECU may have sent its only boot-up frame before RX was ready.
 * Give it a full feedback cycle after the disable SYNC before probing.
 * A moving, faulted or not-yet-disabled responding node needs a stop, not
 * repeated NMT. Never override an explicitly Stopped node. */
static bool needs_pdo_start(const canopen_node_feedback_t *feedback,
                            uint32_t completed_ms,
                            uint32_t now_ms)
{
    if (feedback->heartbeat_valid && feedback->nmt_state == 4U) {
        return false;
    }
    if (feedback->heartbeat_valid &&
        (uint32_t)(now_ms - feedback->last_heartbeat_ms) <= ECU_CANOPEN_HEARTBEAT_TIMEOUT_MS) {
        if (feedback->nmt_state != 0U && feedback->nmt_state != 127U) {
            return false;
        }
        /* TPDOs observed after an old pre-op heartbeat supersede it. */
        return !(feedback->feedback_fresh &&
                 (int32_t)(feedback->last_tpdo0_ms - feedback->last_heartbeat_ms) > 0) &&
               !(feedback->tpdo1_fresh &&
                 (int32_t)(feedback->last_tpdo1_ms - feedback->last_heartbeat_ms) > 0);
    }
    return !feedback->feedback_fresh && !feedback->tpdo1_fresh &&
           ecu_time_elapsed(now_ms, completed_ms, ECU_CANOPEN_DRIVE_PDO_PERIOD_MS);
}

/* Run only after the entire disable group and its SYNC completed. Do not
 * require restart_requested here: re-arming itself needs the missing TPDOs.
 * The separate exit gate below still requires explicit operator authority. */
static void check_stop_feedback(can2_stop_state_t *stop,
                                canopen_master_service_t *canopen,
                                uint32_t now_ms)
{
    if (ecu_time_elapsed(now_ms, stop->nmt_window_ms, ECU_CANOPEN_NODE_RECOVERY_RETRY_MS)) {
        stop->nmt_requested = 0U;
        stop->nmt_window_ms = now_ms;
    }
    stop->awaiting_nodes = 0U;
    for (uint8_t node = ECU_CANOPEN_DRIVE_FR_NODE_ID;
         node <= ECU_CANOPEN_STEER_RR_NODE_ID; ++node) {
        uint8_t bit = (uint8_t)(1U << (node - ECU_CANOPEN_DRIVE_FR_NODE_ID));
        canopen_node_feedback_t feedback;
        if (!canopen_master_service_get_node_feedback(canopen, node, &feedback)) {
            stop->awaiting_nodes |= bit;
            continue;
        }
        bool need_start = needs_pdo_start(&feedback, stop->first_completion_ms, now_ms);
        if (!need_start && disabled_and_stationary(&feedback, stop->first_completion_ms, now_ms)) {
            continue;
        }
        stop->awaiting_nodes |= bit;
        if (need_start && (stop->nmt_requested & bit) == 0U &&
            canopen_master_service_request_nmt(canopen, node,
                                               CANOPEN_MASTER_DEBUG_COMMAND_NMT_OPERATIONAL)) {
            stop->nmt_requested |= bit;
            /* Finish a complete pass before retrying its first missing node. */
            stop->nmt_window_ms = now_ms;
            /* All synchronous targets must be overwritten again before
             * the first SYNC seen by the newly operational node. */
            can2_stop_require_overwrite(stop, now_ms);
            return;
        }
    }
}

can2_stop_action_t can2_stop_poll(can2_stop_state_t *stop,
                                  canopen_master_service_t *canopen,
                                  uint32_t now_ms)
{
    if (stop->phase == CAN2_STOP_INACTIVE) {
        return CAN2_STOP_WAIT;
    }
    if (stop->group != 0U) {
        canopen_master_pdo_group_result_t result =
            canopen_master_service_pdo_group_result(canopen, stop->group);
        if (result == CANOPEN_MASTER_PDO_GROUP_RESULT_PENDING) {
            return CAN2_STOP_WAIT;
        }
        stop->group = 0U;
        if (result != CANOPEN_MASTER_PDO_GROUP_RESULT_COMPLETE) {
            can2_stop_require_overwrite(stop, now_ms);
            stop->last_attempt_ms = now_ms;
            return CAN2_STOP_GROUP_FAILED;
        }
        if (stop->phase == CAN2_STOP_OVERWRITE) {
            stop->phase = CAN2_STOP_VERIFY;
            stop->first_completion_ms = now_ms;
        }
    }

    if (stop->phase == CAN2_STOP_VERIFY) {
        check_stop_feedback(stop, canopen, now_ms);
        if (stop->phase == CAN2_STOP_OVERWRITE) {
            return CAN2_STOP_WAIT; /* NMT used this pass. */
        }
        if (stop->awaiting_nodes == 0U && stop->restart_requested &&
            !stop->reference_uncertain && canopen_master_service_sdo_download_idle(canopen)) {
            return CAN2_STOP_RESUME_IN_ZERO;
        }
        if (stop->awaiting_nodes == 0U ||
            !ecu_time_elapsed(now_ms, stop->last_attempt_ms, ECU_CANOPEN_DRIVE_VELOCITY_REFRESH_MS)) {
            return CAN2_STOP_SAMPLE_FEEDBACK;
        }
    }
    if (!ecu_time_elapsed(now_ms, stop->last_attempt_ms, ECU_CANOPEN_DRIVE_PDO_PERIOD_MS)) {
        return CAN2_STOP_WAIT;
    }
    stop->last_attempt_ms = now_ms;
    return CAN2_STOP_SEND_DISABLE;
}
