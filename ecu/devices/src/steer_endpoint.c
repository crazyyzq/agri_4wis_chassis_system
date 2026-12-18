#include "steer_endpoint.h"

/* BC rotary motor manual, 6041 in position mode. A drive can report
 * completion of its PREVIOUS instruction after missing the final edge.
 * Completion therefore has to be checked against the measured position. */
#define BC_REMOTE_ENABLED    (0x0237U) /* enabled, voltage present, remote */
#define BC_INHIBITED         (0x2948U) /* fault, stopped, halt, limit, following error */
#define BC_MOTION_COMPLETE   (0x0400U)
#define BC_POSITION_ACK      (0x1000U)
#define BC_RUNNING           (0x4000U)

void steer_endpoint_begin(steer_endpoint_t *watch, uint32_t now_ms)
{
    watch->sent_ms = now_ms;
    watch->sample_ms = now_ms;
    watch->still_samples = 0U;
    watch->pending_mask = ECU_STEER_REMOTE_COMMISSION_AXIS_MASK_ALL;
}

static int64_t distance_counts(int32_t a, int32_t b)
{
    int64_t delta = (int64_t)a - (int64_t)b;
    return delta < 0 ? -delta : delta;
}

static bool retry_inhibited(const canopen_node_feedback_t *axis, uint32_t sent_ms)
{
    int32_t current = axis->actual_current_raw;
    return (axis->statusword & BC_REMOTE_ENABLED) != BC_REMOTE_ENABLED ||
           (axis->statusword & BC_INHIBITED) != 0U ||
           axis->fault_latched != 0U ||
           (axis->emcy_fault_count != 0U &&
            (int32_t)(axis->last_emcy_fault_ms - sent_ms) >= 0) ||
           (axis->tpdo1_fresh &&
            (current >= ECU_STEER_ZERO_STALL_CURRENT_10MA ||
             current <= -ECU_STEER_ZERO_STALL_CURRENT_10MA)) ||
           distance_counts(axis->actual_position_counts, 0) >
               ECU_CANOPEN_STEER_MAX_POSITION_COUNTS + ECU_STEER_ENDPOINT_TOLERANCE_COUNTS;
}

/* Used only when normal 20 ms target generation has nothing new to send.
 * No waiting on a wheel: this routine never delays normal PDO production. */
bool steer_endpoint_retry_due(steer_endpoint_t *watch,
                              const canopen_master_service_t *bus,
                              const ecu_hardware_config_t *config,
                              const int32_t sent_counts[ECU_WHEEL_COUNT],
                              uint32_t now_ms)
{
    if (watch->pending_mask == 0U) {
        return false;
    }
    if ((uint32_t)(now_ms - watch->sent_ms) >= ECU_CANOPEN_PRESTEER_TIMEOUT_MS) {
        watch->pending_mask = 0U;
        return false;
    }

    int32_t positions[ECU_WHEEL_COUNT];
    bool complete_sample = true;
    bool still = true;
    bool drift = false;
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        uint8_t bit = (uint8_t)(1U << wheel);
        canopen_node_feedback_t axis;
        if (!canopen_master_service_get_node_feedback(bus, config->steer_nodes[wheel].node_id, &axis) ||
            (int32_t)(now_ms - axis.last_tpdo0_ms) < 0) {
            /* A producer raced this poll. A later poll must collect real data. */
            complete_sample = false;
            continue;
        }
        if (!axis.tpdo0_valid || !axis.feedback_fresh ||
            (uint32_t)(now_ms - axis.last_tpdo0_ms) > ECU_STEER_REMOTE_COMMISSION_POST_COMMAND_TPDO_TIMEOUT_MS ||
            (!axis.tpdo1_fresh && !axis.statusword_from_sdo)) {
            watch->pending_mask = 0U; /* Never re-arm on reconnection. */
            return false;
        }
        if ((int32_t)(axis.last_tpdo0_ms - watch->sample_ms) <= 0) {
            complete_sample = false;
            continue;
        }

        /* Retire arrivals immediately, even before slower type-10 status.
         * A wheel leaving a previously seen endpoint is NOT a missed edge. */
        positions[wheel] = axis.actual_position_counts;
        bool outside = distance_counts(positions[wheel], sent_counts[wheel]) >
                       ECU_STEER_ENDPOINT_TOLERANCE_COUNTS;
        if (!outside) {
            watch->pending_mask &= (uint8_t)~bit;
        } else if ((watch->pending_mask & bit) == 0U) {
            watch->pending_mask = 0U;
            return false;
        }

        uint32_t status_ms = axis.tpdo1_fresh ? axis.last_tpdo1_ms : axis.statusword_sdo_ms;
        if ((int32_t)(status_ms - watch->sent_ms) <= 0) {
            complete_sample = false;
            continue;
        }
        if (retry_inhibited(&axis, watch->sent_ms)) {
            watch->pending_mask = 0U;
            return false;
        }
        /* An accepted, unfinished instruction still belongs to the drive. */
        if ((outside && (axis.statusword & (BC_POSITION_ACK | BC_MOTION_COMPLETE)) == BC_POSITION_ACK) ||
            (axis.statusword & BC_RUNNING) != 0U ||
            axis.actual_velocity_units > ECU_CAN2_ZERO_SPEED_VELOCITY_UNITS ||
            axis.actual_velocity_units < -ECU_CAN2_ZERO_SPEED_VELOCITY_UNITS) {
            still = false;
        }
        if (watch->still_samples != 0U &&
            distance_counts(positions[wheel], watch->anchor_counts[wheel]) >=
                ECU_CANOPEN_STEER_POSITION_TRIGGER_THRESHOLD_COUNTS) {
            drift = true;
        }
    }

    if (!still) {
        watch->still_samples = 0U;
    }
    if (!complete_sample || !still || watch->pending_mask == 0U) {
        return false;
    }
    watch->sample_ms = now_ms;
    if (drift || watch->still_samples == 0U) {
        for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
            watch->anchor_counts[wheel] = positions[wheel];
        }
        watch->still_samples = 1U;
    } else if (watch->still_samples < ECU_STEER_ENDPOINT_STILL_SAMPLES) {
        watch->still_samples++;
    }
    return watch->still_samples >= ECU_STEER_ENDPOINT_STILL_SAMPLES;
}
