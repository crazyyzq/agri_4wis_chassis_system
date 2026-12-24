#ifndef LIFT_SOFT_STOP_H
#define LIFT_SOFT_STOP_H

#include <stdbool.h>
#include <stdint.h>
#include "ecu_config.h"

/* CAN3 owns this state. The last signed RUNNING increments are frozen at
 * neutral; feedback can abort the plan but never move its destination. */
typedef struct {
    int32_t step_counts[ECU_WHEEL_COUNT];
    int32_t origin_counts[ECU_WHEEL_COUNT];
    uint32_t started_ms;
    uint32_t intervals;
    uint32_t sent;
    uint32_t zero_samples;
} lift_soft_stop_t;

bool lift_soft_stop_plan(lift_soft_stop_t *plan, int32_t sign, int32_t endpoint,
                         const int32_t issued[], const int32_t measured[],
                         uint32_t now_ms);

/* Produce the next absolute point. Once the ramp is over, hold only its
 * final position, never the original operator endpoint. */
void lift_soft_stop_next(const lift_soft_stop_t *plan, const int32_t issued[],
                         int32_t target[]);

#endif
