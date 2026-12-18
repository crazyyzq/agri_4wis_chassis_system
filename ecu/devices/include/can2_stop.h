#ifndef CAN2_STOP_H
#define CAN2_STOP_H

#include "canopen_master_service.h"

/* Owned by the CAN2 task. A locally completed group permits feedback
 * sampling; only post-stop drive evidence permits a deliberate restart. */
typedef enum {
    CAN2_STOP_INACTIVE = 0,
    CAN2_STOP_OVERWRITE,
    CAN2_STOP_VERIFY
} can2_stop_phase_t;

typedef struct {
    can2_stop_phase_t phase;
    bool clear_current;
    bool clear_homing;
    bool reference_uncertain;
    bool restart_requested;
    uint8_t awaiting_nodes; /* bit 0 = Node1 ... bit 7 = Node8 */
    uint8_t nmt_requested;
    uint32_t group;
    uint32_t last_attempt_ms;
    uint32_t first_completion_ms;
    uint32_t denied_sequence;
    uint32_t nmt_window_ms;
} can2_stop_state_t;

typedef enum {
    CAN2_STOP_WAIT,
    CAN2_STOP_SEND_DISABLE,
    CAN2_STOP_SAMPLE_FEEDBACK,
    CAN2_STOP_GROUP_FAILED,
    CAN2_STOP_RESUME_IN_ZERO
} can2_stop_action_t;

void can2_stop_require_overwrite(can2_stop_state_t *stop, uint32_t now_ms);
can2_stop_action_t can2_stop_poll(can2_stop_state_t *stop,
                                  canopen_master_service_t *canopen,
                                  uint32_t now_ms);

#endif
