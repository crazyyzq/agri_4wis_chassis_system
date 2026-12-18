#ifndef STEER_ENDPOINT_H
#define STEER_ENDPOINT_H

#include "canopen_master_service.h"
#include "ecu_config.h"

/* CAN2-owned observation of a single absolute target. No command queue,
 * no CAN writes and no independent source of steering authority. */
typedef struct {
    uint32_t sent_ms;
    uint32_t sample_ms;
    int32_t anchor_counts[ECU_WHEEL_COUNT];
    uint8_t pending_mask; /* bit 0..3 = Node5..8 not yet observed at target */
    uint8_t still_samples;
    uint8_t last_retry_mask;
    uint32_t retry_count;
} steer_endpoint_t;

void steer_endpoint_begin(steer_endpoint_t *watch, uint32_t now_ms);
bool steer_endpoint_retry_due(steer_endpoint_t *watch,
                              const canopen_master_service_t *bus,
                              const ecu_hardware_config_t *config,
                              const int32_t sent_counts[ECU_WHEEL_COUNT],
                              uint32_t now_ms);

#endif
