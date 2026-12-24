#include "lift_soft_stop.h"

#define PERIOD_MS ECU_CANOPEN_LIFT_INTERPOLATION_PERIOD_MS
#define MIN_INTERVALS (ECU_LIFT_SOFT_STOP_MIN_RAMP_MS / PERIOD_MS)
#define MAX_INTERVALS (ECU_LIFT_SOFT_STOP_MAX_RAMP_MS / PERIOD_MS)

_Static_assert(MIN_INTERVALS >= 2U && MIN_INTERVALS <= MAX_INTERVALS &&
               MAX_INTERVALS <= 100U, "invalid lift stop interval count");
_Static_assert(ECU_LIFT_SOFT_STOP_MIN_RAMP_MS % PERIOD_MS == 0U &&
               ECU_LIFT_SOFT_STOP_MAX_RAMP_MS % PERIOD_MS == 0U,
               "align lift stop duration with CAN3 interpolation");

bool lift_soft_stop_plan(lift_soft_stop_t *plan, int32_t sign, int32_t endpoint,
                         const int32_t issued[], const int32_t measured[],
                         uint32_t now_ms)
{
    const int32_t budget = (int32_t)((ECU_LIFT_SOFT_STOP_TRAVEL_MM -
                                      ECU_LIFT_SOFT_STOP_RESERVE_MM) * ECU_LIFT_MM_TO_COUNTS);
    const int64_t max_step =
        ((int64_t)ECU_LIFT_INTERPOLATION_SPEED_COUNTS_PER_SEC * PERIOD_MS + 999) / 1000;
    int64_t fastest = 0;
    uint32_t limit = MAX_INTERVALS;
    if ((sign != -1 && sign != 1) || max_step <= 0 || budget <= 0) {
        return false;
    }

    for (uint32_t leg = 0U; leg < ECU_WHEEL_COUNT; ++leg) {
        const int64_t step = (int64_t)sign * plan->step_counts[leg];
        const int64_t lead = (int64_t)sign * ((int64_t)issued[leg] - measured[leg]);
        const int64_t remaining = (int64_t)sign * ((int64_t)endpoint - issued[leg]);
        if (step <= 0 || step > max_step || lead < 0 || lead >= budget || remaining <= 0) {
            return false;
        }

        /* For N intervals the new increments sum to at most (N-1)*step/2.
         * The shortest available distance governs the entire group. */
        const int64_t room = remaining < budget - lead ? remaining : budget - lead;
        const int64_t fit = 1 + (2 * room) / step;
        if (fit < limit) {
            limit = (uint32_t)fit;
        }
        if (step > fastest) {
            fastest = step;
        }
    }
    if (limit < MIN_INTERVALS) {
        return false;
    }
    uint32_t desired = (uint32_t)((fastest * MAX_INTERVALS + max_step - 1) / max_step);
    if (desired < MIN_INTERVALS) {
        desired = MIN_INTERVALS;
    }
    plan->intervals = desired < limit ? desired : limit;
    plan->started_ms = now_ms;
    plan->sent = 0U;
    plan->zero_samples = 0U;
    for (uint32_t leg = 0U; leg < ECU_WHEEL_COUNT; ++leg) {
        plan->origin_counts[leg] = measured[leg];
    }
    return true;
}

void lift_soft_stop_next(const lift_soft_stop_t *plan, const int32_t issued[],
                         int32_t target[])
{
    /* Velocity fraction 1 - 3u^2 + 2u^3 has zero slope at both ends.
     * Complementary weights add to one. Signed integer division truncates
     * toward zero, so rounding cannot add travel or reverse an axis. */
    const int64_t n = plan->intervals;
    const int64_t j = plan->sent < plan->intervals ? plan->sent + 1U : n;
    const int64_t weight = (n - j) * (n - j) * (n + 2 * j);
    const int64_t divisor = n * n * n;
    for (uint32_t leg = 0U; leg < ECU_WHEEL_COUNT; ++leg) {
        target[leg] = issued[leg] + (int32_t)(plan->step_counts[leg] * weight / divisor);
    }
}
