#include <string.h>

#include "FreeRTOS.h"
#include "ecu_config.h"
#include "ecu_time.h"
#include "sbus_service.h"
#include "task.h"

void sbus_service_init(sbus_service_t *service, uint32_t timeout_ms)
{
    if (service == 0) {
        return;
    }
    memset(service, 0, sizeof(*service));
    service->timeout_ms = timeout_ms;
}

static void copy_decoded(sbus_service_t *service,
                         const sbus_decoded_frame_t *decoded,
                         uint32_t now_ms)
{
    sbus_service_snapshot_t *snapshot = &service->snapshot;
    snapshot->frame_count++;
    snapshot->frame_lost = decoded->frame_lost;
    if (decoded->failsafe) {
        /* A receiver failsafe is authoritative even with the lost-frame bit.
         * Do not let a later good frame erase it before the task sees it. */
        service->failsafe_pending = true;
        snapshot->failsafe = true;
        snapshot->connected = false;
        return;
    }
    if (decoded->frame_lost) {
        /* The receiver may repeat the previous throttle, or output fallback
         * values. Neither is evidence of a fresh operator command. */
        return;
    }

    /* A malformed 11-bit value would look like a valid full-scale stick
     * after conversion. Discard the entire sample without renewing its age;
     * the regular lost-frame policy handles isolated and sustained errors. */
    for (uint8_t i = 0U; i < SBUS_CHANNEL_COUNT; ++i) {
        if (decoded->channels[i] < ECU_SBUS_RAW_CREDIBLE_MIN ||
            decoded->channels[i] > ECU_SBUS_RAW_CREDIBLE_MAX) {
            snapshot->frame_lost = true;
            snapshot->decode_error_count++;
            return;
        }
    }

    /* The first frame after an outage can arrive between two task polls.
     * Preserve that outage once; do not resurrect the previous authority. */
    if (snapshot->connected &&
        ecu_time_elapsed(now_ms, snapshot->last_frame_ms, service->timeout_ms)) {
        service->timeout_pending = true;
    }
    for (uint8_t i = 0U; i < SBUS_CHANNEL_COUNT; ++i) {
        snapshot->channels[i] = decoded->channels[i];
    }
    snapshot->valid = true;
    snapshot->connected = true;
    snapshot->failsafe = false;
    snapshot->channel17 = decoded->channel17;
    snapshot->channel18 = decoded->channel18;
    snapshot->last_frame_ms = now_ms;
}

void sbus_service_feed_byte_from_isr(sbus_service_t *service, uint8_t byte, uint32_t now_ms)
{
    if (service == 0) {
        return;
    }
    if (service->frame_position == 0U && byte != 0x0FU) {
        return;
    }
    service->frame_buffer[service->frame_position++] = byte;
    if (service->frame_position < SBUS_FRAME_LENGTH) {
        return;
    }

    sbus_decoded_frame_t decoded;
    if (!service->frame_corrupt &&
        sbus_decode_frame(service->frame_buffer, SBUS_FRAME_LENGTH, &decoded) == SBUS_DECODE_OK) {
        copy_decoded(service, &decoded, now_ms);
    } else {
        service->snapshot.decode_error_count++;
    }
    service->frame_position = 0U;
    service->frame_corrupt = false;
}

void sbus_service_note_rx_idle_from_isr(sbus_service_t *service)
{
    if (service == 0) {
        return;
    }

    /* RX line idle is the hardware frame boundary. A non-zero position here
     * means the UART stopped before a complete 25-byte SBUS frame arrived, so
     * the partial buffer must be dropped before the next frame starts.
     */
    if (service->frame_position != 0U) {
        service->snapshot.decode_error_count++;
        service->frame_position = 0U;
    }
    service->frame_corrupt = false;
}

void sbus_service_note_uart_error_from_isr(sbus_service_t *service)
{
    if (service != 0) {
        service->snapshot.uart_error_count++;
        /* SBUS has no payload CRC. A bad UART character can leave the header
         * and footer intact; discard that frame at the next boundary. */
        service->frame_corrupt = true;
    }
}

void sbus_service_poll(sbus_service_t *service, uint32_t now_ms)
{
    if (service == 0) {
        return;
    }
    taskENTER_CRITICAL();
    /* An ISR may have published a newer tick after the task sampled now_ms.
     * Signed age distinguishes that scheduling skew from wraparound expiry. */
    int32_t age_ms = (int32_t)(now_ms - service->snapshot.last_frame_ms);
    bool expired = age_ms >= 0 ? (uint32_t)age_ms >= service->timeout_ms :
                   service->snapshot.last_frame_ms - now_ms > ECU_CONTROL_SNAPSHOT_MAX_FUTURE_SKEW_MS;
    if (service->snapshot.connected && expired) {
        service->snapshot.connected = false;
        service->timeout_pending = true;
    }
    taskEXIT_CRITICAL();
}

void sbus_service_get_snapshot(sbus_service_t *service, sbus_service_snapshot_t *out)
{
    if (service == 0 || out == 0) {
        return;
    }

    /* The UART ISR updates this structure byte-by-byte as SBUS frames arrive.
     * Copy it with interrupts masked so the remote-control task never consumes
     * a half-updated channel array or mixed frame counters.
     */
    taskENTER_CRITICAL();
    *out = service->snapshot;
    out->failsafe |= service->failsafe_pending;
    if (out->failsafe || service->timeout_pending) {
        out->connected = false;
    }
    service->failsafe_pending = false;
    service->timeout_pending = false;
    taskEXIT_CRITICAL();
}
