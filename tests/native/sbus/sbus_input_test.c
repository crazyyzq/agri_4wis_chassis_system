/* Host regression: feed real 25-byte SBUS frames, not precomputed FSM flags.
 * Run from the repository root with a C11 compiler, for example:
 * zig cc -std=c11 -Wall -Wextra -Werror -Itests/native/sbus -Iecu/common/include
 *   -Iecu/config/include -Iecu/diag/include -Iecu/drivers/sbus/include
 *   -Iecu/protocol/sbus/include -Iecu/remote/include tests/native/sbus/sbus_input_test.c
 *   ecu/drivers/sbus/src/sbus_service.c ecu/protocol/sbus/src/sbus_decoder.c
 *   ecu/config/src/ecu_config.c ecu/remote/src/remote_sbus_mapper.c
 *   ecu/remote/src/remote_discrete.c ecu/remote/src/remote_power_fsm.c
 *   ecu/remote/src/remote_estop_fsm.c -o tmp/sbus_input_test.exe
 */
#include <stdio.h>
#include <string.h>

#include "remote_estop_fsm.h"
#include "remote_power_fsm.h"
#include "remote_sbus_mapper.h"
#include "sbus_service.h"

static sbus_service_t rx;
static remote_sbus_mapper_t mapper;
static uint16_t channels[16];
static unsigned failures;

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #expr); failures++; \
} } while (0)

static void init(void)
{
    sbus_service_init(&rx, 100U);
    remote_sbus_mapper_init(&mapper, 0U);
    for (unsigned i = 0; i < 16; i++) {
        channels[i] = 1002; /* Center */
    }
    channels[2] = 282; /* Throttle low */
}

static void receive(uint32_t ms, uint8_t flags, uint8_t footer)
{
    uint8_t frame[25] = {0x0F};
    for (unsigned i = 0; i < 16; i++) {
        for (unsigned bit = 0; bit < 11; bit++) {
            unsigned index = i * 11 + bit;
            frame[1 + index / 8] |= ((channels[i] >> bit) & 1U) << (index % 8);
        }
    }
    frame[23] = flags;
    frame[24] = footer;
    for (unsigned pos = 0; pos < sizeof(frame); pos++) {
        sbus_service_feed_byte_from_isr(&rx, frame[pos], ms);
    }
}

static remote_input_snapshot_t sample(uint32_t ms)
{
    sbus_service_snapshot_t snapshot;
    sbus_service_poll(&rx, ms);
    sbus_service_get_snapshot(&rx, &snapshot);
    remote_sbus_sample_t raw = {
        .valid = snapshot.valid, .connected = snapshot.connected,
        .failsafe = snapshot.failsafe, .frame_lost = snapshot.frame_lost,
        .frame_count = snapshot.frame_count, .decode_error_count = snapshot.decode_error_count,
        .uart_error_count = snapshot.uart_error_count, .last_frame_ms = snapshot.last_frame_ms,
    };
    memcpy(raw.channels, snapshot.channels, sizeof(raw.channels));
    remote_sbus_sample_t ppm;
    remote_input_snapshot_t input;
    remote_sbus_mapper_build_ppm_sample(&raw, &ppm);
    remote_sbus_mapper_build_input(&mapper, &ppm, ecu_config_default(), ms, &input);
    return input;
}

static void scattered_decode_errors(void)
{
    init();
    for (uint32_t t = 0; t <= 2200; t += 10) {
        receive(t, 0, (t % 200 == 190) ? 0xff : 0);
        remote_input_snapshot_t input = sample(t);
        remote_estop_fsm_t estop;
        remote_estop_fsm_init(&estop, t);
        remote_preconditions_t p = {0};
        remote_estop_fsm_update(&estop, &input, &p);
        CHECK(input.sbus_valid && !input.sbus_timeout && estop.state == REMOTE_ESTOP_CLEAR);
    }
    CHECK(rx.snapshot.decode_error_count == 11);
}

static void ch4_is_analog(void)
{
    for (unsigned i = 0; i < 2; i++) {
        init();
        channels[3] = i ? 1242 : 682; /* 1650 or 1300 PPM */
        for (uint32_t t = 0; t <= 100; t += 10) {
            receive(t, 0, 0);
            remote_input_snapshot_t input = sample(t);
            CHECK(!input.credibility_error && input.power == REMOTE_POS_CENTER);
        }
        channels[3] = 1722;
        receive(110, 0, 0);
        CHECK(sample(110).power == REMOTE_POS_CENTER);
        receive(190, 0, 0);
        CHECK(sample(190).power == REMOTE_POS_HIGH);
        channels[3] = 282; /* Crossing between samples must release the old endpoint. */
        receive(200, 0, 0);
        CHECK(sample(200).power == REMOTE_POS_CENTER);
    }
}

static void bad_frames_never_extend_motion(void)
{
    init();
    receive(100, 0, 0);
    CHECK(sample(99).sbus_valid); /* ISR received after the task read its tick. */
    channels[2] = 1722;
    receive(110, 4, 0);
    CHECK(sample(110).throttle_per_mille == 0);
    sbus_service_note_uart_error_from_isr(&rx);
    receive(120, 0, 0);
    CHECK(sample(120).throttle_per_mille == 0);
    for (uint32_t t = 130; t <= 190; t += 10) {
        receive(t, 4, 0);
    }
    CHECK(rx.snapshot.last_frame_ms == 100);
    CHECK(sample(199).sbus_valid);
    CHECK(sample(200).sbus_timeout);
    receive(210, 0, 0);
    CHECK(sample(210).throttle_per_mille == 1000);
    receive(220, 4, 0);
    channels[2] = 282;
    receive(230, 0, 0);
    CHECK(sample(230).throttle_per_mille == 0);
    init();
    receive(UINT32_MAX - 20U, 0, 0);
    CHECK(sample(78).sbus_valid);
    CHECK(sample(79).sbus_timeout);
    init();
    receive(200, 0, 0);
    CHECK(sample(100).sbus_timeout); /* Not a one-tick scheduling skew. */
}

static void raw_extremes_cannot_be_commands(void)
{
    init();
    receive(0, 0, 0);
    CHECK(sample(0).sbus_valid);
    channels[2] = 2047;
    receive(10, 0, 0);
    remote_input_snapshot_t bad = sample(10);
    CHECK(bad.throttle_per_mille == 0 && bad.sbus_sample_repeated);
    CHECK(bad.traction_quality == REMOTE_TRACTION_NO_INCREASE);
    channels[2] = 1722;
    receive(20, 0, 0);
    CHECK(sample(20).throttle_per_mille == 1000);
    channels[0] = 0;
    for (unsigned t = 30; t <= 120; t += 10) {
        receive(t, 0, 0);
        bad = sample(t);
        CHECK(bad.steer_per_mille == 0);
        if (t == 70) CHECK(bad.traction_quality == REMOTE_TRACTION_RAMP_DOWN);
    }
    CHECK(bad.sbus_timeout);
    receive(130, 8, 0);
    CHECK(sample(130).sbus_failsafe);
}

static void emergency_events_survive_new_input(void)
{
    init();
    receive(0, 0, 0);
    receive(10, 0x0c, 0); /* Failsafe has priority over frame_lost. */
    receive(20, 0, 0);
    CHECK(sample(20).sbus_failsafe);
    receive(30, 0, 0);
    CHECK(!sample(30).sbus_failsafe);
    receive(132, 0, 0); /* RX returned before the task noticed the gap. */
    CHECK(sample(135).sbus_timeout);
    CHECK(sample(140).sbus_valid);
    for (unsigned i = 0; i < 2; i++) {
        init();
        remote_estop_fsm_t estop;
        remote_estop_fsm_init(&estop, 0);
        remote_preconditions_t p = {0};
        channels[12] = i ? 282 : 1722;
        for (unsigned t = 0; t <= 80; t += 10) {
            receive(t, 0, 0);
            remote_input_snapshot_t input = sample(t);
            remote_estop_fsm_update(&estop, &input, &p);
        }
        CHECK(estop.state == REMOTE_ESTOP_LATCHED && estop.estop_source == ECU_ESTOP_SOURCE_CH13);
    }
}

static void stale_sample_cannot_finish_a_gesture(void)
{
    remote_estop_fsm_t estop;
    remote_estop_fsm_init(&estop, 0);
    remote_preconditions_t stationary = { .standstill_permitted = true };
    remote_input_snapshot_t neutral = {
        .sbus_valid = true, .ch13_estop = REMOTE_POS_HIGH,
    };
    remote_estop_fsm_update(&estop, &neutral, &stationary);
    CHECK(estop.state == REMOTE_ESTOP_LATCHED);
    neutral.ch13_estop = REMOTE_POS_CENTER;
    remote_estop_fsm_update(&estop, &neutral, &stationary);
    neutral.sbus_sample_repeated = true;
    for (unsigned t = 1000; t <= 1020; t += 5) {
        neutral.now_ms = t;
        remote_estop_fsm_update(&estop, &neutral, &stationary);
    }
    CHECK(estop.state == REMOTE_ESTOP_LATCHED);
    init();
    channels[4] = 1722;
    receive(10, 0, 0);
    CHECK(sample(10).gear == REMOTE_POS_CENTER);
    CHECK(sample(95).gear == REMOTE_POS_CENTER);
    init();
    remote_power_fsm_t power;
    remote_power_fsm_init(&power, 0);
    remote_preconditions_t p = {
        .active_gear = ECU_GEAR_REQUEST_P, .zero_speed = true, .throttle_low = true,
        .standstill_permitted = true, .steering_neutral = true,
        .arm_ready = true, .can1_power_online = true, .link_online = true,
    };
    receive(0, 0, 0);
    remote_input_snapshot_t centered = sample(0);
    remote_power_fsm_update(&power, &centered, &p, ecu_config_default());
    channels[3] = 1722;
    for (unsigned t = 5; t <= 450; t += 5) {
        if (t <= 410 && t % 10 == 0) {
            receive(t, 0, 0);
        }
        remote_input_snapshot_t input = sample(t);
        remote_power_fsm_update(&power, &input, &p, ecu_config_default());
    }
    CHECK(!power.high_voltage_enable_request);
    channels[3] = 1242;
    receive(460, 0, 0);
    remote_input_snapshot_t released = sample(460);
    remote_power_fsm_update(&power, &released, &p, ecu_config_default());
    CHECK(!power.high_voltage_enable_request);
    channels[3] = 1722;
    for (unsigned t = 470; t <= 920; t += 10) {
        receive(t, 0, 0);
        remote_input_snapshot_t input = sample(t);
        remote_power_fsm_update(&power, &input, &p, ecu_config_default());
    }
    CHECK(power.high_voltage_enable_request);
}

int main(void)
{
    scattered_decode_errors();
    ch4_is_analog();
    bad_frames_never_extend_motion();
    raw_extremes_cannot_be_commands();
    emergency_events_survive_new_input();
    stale_sample_cannot_finish_a_gesture();
    printf("SBUS input regression: %u failures\n", failures);
    return failures != 0;
}
