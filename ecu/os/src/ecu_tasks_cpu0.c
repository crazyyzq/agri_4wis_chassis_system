#include <stdbool.h>
#include <string.h>

#include "analog_input_service.h"
#include "analog_modbus_device.h"
#include "can_bus_hw.h"
#include "can_bus_service.h"
#include "canopen_master_service.h"
#include "commissioning_debug.h"
#include "command_arbiter.h"
#include "dio_hw.h"
#include "dio_service.h"
#include "ecu_config.h"
#include "ecu_control_snapshot_mailbox.h"
#include "ecu_tasks.h"
#include "ipc_snapshot.h"
#include "lift_hydraulic_device.h"
#include "modbus_master_service.h"
#include "motion_device.h"
#include "power_device.h"
#include "remote_manager.h"
#include "remote_sbus_mapper.h"
#include "runtime_monitor.h"
#include "safety_manager.h"
#include "sbus_service.h"
#include "sbus_uart_hw.h"
#include "status_led_service.h"
#include "uart_rs485_hw.h"
#include "vehicle_command_executor.h"
#include "vehicle_state.h"

/* CPU0 owns all safety-critical runtime state. Each task updates one slice of
 * this context and passes snapshots to upper layers; remote and control code do
 * not access board drivers directly.
 */
typedef struct {
    bool initialized;
    sbus_service_t sbus;
    sbus_service_snapshot_t sbus_snapshot;
    can_bus_service_t can1_power;
    power_device_state_t power_device;
    power_device_snapshot_t power_snapshot;
    bms_status_mailbox_t bms_status_mailbox;
    canopen_master_service_t can2_motion_canopen;
    canopen_master_service_t can3_lift_hydraulic_canopen;
    commissioning_debug_context_t commissioning_debug;
    dio_service_t dio;
    uart_rs485_hw_t rs485_1_hw;
    uart_rs485_hw_t rs485_2_hw;
    modbus_master_service_t adc_modbus_master;
    modbus_master_service_t warning_light_modbus_master;
    analog_modbus_device_state_t analog_modbus_adc;
    analog_input_service_t analog_inputs;
    analog_input_snapshot_t analog_snapshot;
    remote_sbus_mapper_t remote_sbus_mapper;
    remote_manager_t remote_manager;
    remote_control_request_t remote_request;
    remote_request_mailbox_t remote_request_mailbox;
    auto_control_request_t auto_request;
    vehicle_safety_snapshot_t safety_snapshot;
    safety_snapshot_mailbox_t safety_snapshot_mailbox;
    ecu_hardware_feedback_snapshot_t hardware_feedback;
    vehicle_actuator_command_t final_command;
    bool adjust_neutral_seen; /* Vehicle task only, shared decision for both buses. */
    vehicle_executor_state_t executor;
    vehicle_state_snapshot_t vehicle_state;
    ipc_snapshot_t cpu0_snapshot;
    status_led_service_t status_led;
    uint32_t last_debug_monitor_ms;
    uint32_t last_can3_feedback_sync_ms;
#if ECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION
    uint32_t pre_hv_window_closed; /* One-way latch, cleared only at cold boot. */
#endif
} ecu_runtime_context_t;

static ecu_runtime_context_t s_runtime;

/* Periodic task wrappers timestamp a step at entry. A higher-priority
 * publisher can run while the consumer is preparing its input, so a coherent
 * mailbox snapshot may legitimately be a few milliseconds newer than the
 * consumer's saved now_ms. Plain unsigned subtraction turns that case into a
 * near-UINT32_MAX age and falsely trips the fail-safe path.
 */
static bool control_snapshot_timestamp_is_fresh(uint32_t now_ms,
                                                uint32_t timestamp_ms,
                                                uint32_t stale_timeout_ms)
{
    int32_t signed_age_ms = (int32_t)(now_ms - timestamp_ms);
    if (signed_age_ms >= 0) {
        return (uint32_t)signed_age_ms <= stale_timeout_ms;
    }

    uint32_t future_skew_ms = timestamp_ms - now_ms;
    return future_skew_ms <= ECU_CONTROL_SNAPSHOT_MAX_FUTURE_SKEW_MS;
}

/* Keep this table in ecu_cpu0_task_id_t order.  ecu_cpu0_task_descriptor()
 * indexes it directly when main_cpu0.c creates FreeRTOS tasks.  Priorities are
 * intentionally not sorted here.  Safety is always highest; CAN2 motion owns
 * the realtime steering/drive PDO lane and must preempt diagnostics/printf.
 * Remote and vehicle tasks still run above non-realtime buses so operator
 * intent is sampled before each field-bus update.  The diagnostic task is kept
 * deliberately low priority because UART printf is useful for commissioning
 * but must never steal time from realtime CAN2/CAN3 output.
 */
static const ecu_task_descriptor_t s_cpu0_tasks[ECU_TASK_CPU0_COUNT] = {
    { "safety", ECU_CPU0_SAFETY_PERIOD_MS, 31U, 1024U },
    { "can2_motion", ECU_CPU0_CAN2_MOTION_PERIOD_MS, 30U, 1536U },
    { "remote", ECU_CPU0_REMOTE_PERIOD_MS, 28U, 1536U },
    { "vehicle", ECU_CPU0_CONTROL_PERIOD_MS, 27U, 1536U },
    { "can1_power", ECU_CPU0_POWER_PERIOD_MS, 22U, 1024U },
    { "can3_lift", ECU_CPU0_LIFT_HYD_PERIOD_MS, 29U, 1536U },
    { "io", ECU_CPU0_IO_PERIOD_MS, 16U, 1024U },
    { "diag", ECU_CPU0_DIAG_PERIOD_MS, 8U, 2048U }
};

void ecu_task_runtime_init(uint32_t now_ms)
{
    if (s_runtime.initialized) {
        return;
    }

    const ecu_hardware_config_t *hardware_config = ecu_hardware_config_default();

    memset(&s_runtime, 0, sizeof(s_runtime));

    sbus_service_init(&s_runtime.sbus, REMOTE_FAILSAFE_TIMEOUT_MS);
    if (!sbus_uart_hw_init(&s_runtime.sbus)) {
        s_runtime.sbus.snapshot.uart_error_count++;
    }

    can_bus_service_init(&s_runtime.can1_power, hardware_config->can1_bitrate);
    power_device_init(&s_runtime.power_device);
    if (hardware_config->power_protocol == ECU_POWER_PROTOCOL_SUPPLIER_CAN &&
        !can_bus_hw_init_can1_power(&s_runtime.can1_power,
                                    hardware_config->can1_bitrate)) {
        can_bus_service_note_error_from_isr(&s_runtime.can1_power);
    }

    if (!canopen_master_service_init(&s_runtime.can2_motion_canopen,
                                     CANOPEN_MASTER_BUS_CAN2,
                                     hardware_config->can2_bitrate,
                                     ECU_CANOPEN_MASTER_NODE_ID,
                                     ECU_CANOPEN_BC2_DIAG_NODE_ID,
                                     now_ms)) {
        s_runtime.can2_motion_canopen.snapshot.last_error = -1;
    }

    if (!canopen_master_service_init(&s_runtime.can3_lift_hydraulic_canopen,
                                     CANOPEN_MASTER_BUS_CAN3,
                                     hardware_config->can3_bitrate,
                                     ECU_CANOPEN_MASTER_NODE_ID,
                                     ECU_CANOPEN_LIFT_FR_NODE_ID,
                                     now_ms)) {
        s_runtime.can3_lift_hydraulic_canopen.snapshot.last_error = -1;
    }

    commissioning_debug_init(&s_runtime.commissioning_debug, hardware_config);

    dio_service_init(&s_runtime.dio,
                     hardware_config->dio_active_high,
                     hardware_config->dio_managed_output_mask);
    dio_hw_attach_outputs(&s_runtime.dio);

    analog_input_service_init(&s_runtime.analog_inputs);
    analog_modbus_device_init(&s_runtime.analog_modbus_adc);

    modbus_master_service_init(&s_runtime.adc_modbus_master,
                               hardware_config->modbus_adc_poll_period_ms,
                               hardware_config->modbus_adc_response_timeout_ms);
    modbus_master_service_init(&s_runtime.warning_light_modbus_master,
                               hardware_config->modbus_warning_light_request_period_ms,
                               hardware_config->modbus_warning_light_response_timeout_ms);

    if (!uart_rs485_1_hw_init(&s_runtime.rs485_1_hw,
                              hardware_config->modbus_adc_baudrate)) {
        s_runtime.adc_modbus_master.snapshot.error_count++;
    }
    if (!uart_rs485_2_hw_init(&s_runtime.rs485_2_hw,
                              hardware_config->modbus_warning_light_baudrate)) {
        s_runtime.warning_light_modbus_master.snapshot.error_count++;
    }

    remote_sbus_mapper_init(&s_runtime.remote_sbus_mapper, now_ms);
    remote_manager_init(&s_runtime.remote_manager, now_ms);
    vehicle_actuator_command_safe_default(&s_runtime.final_command);
    vehicle_command_executor_init(&s_runtime.executor);
    ipc_snapshot_init(&s_runtime.cpu0_snapshot);
    status_led_service_init(&s_runtime.status_led, now_ms);

    s_runtime.safety_snapshot.brake_release_allowed = false;
    s_runtime.safety_snapshot.zero_speed_confirmed = false;
    s_runtime.hardware_feedback.zero_speed_confirmed = false;
    s_runtime.hardware_feedback.hydraulic_stopped = true;
    s_runtime.safety_snapshot.primary_diag = DIAG_OK;
    s_runtime.initialized = true;
}

static void ecu_runtime_init_once(uint32_t now_ms)
{
    ecu_task_runtime_init(now_ms);
}

static void remote_sbus_sample_from_service(const sbus_service_snapshot_t *service,
                                            remote_sbus_sample_t *out)
{
    if (service == 0 || out == 0) {
        return;
    }

    memset(out, 0, sizeof(*out));
    for (uint32_t channel = 0U; channel < ECU_SBUS_CHANNEL_COUNT; ++channel) {
        out->channels[channel] = service->channels[channel];
    }
    out->valid = service->valid;
    out->connected = service->connected;
    out->failsafe = service->failsafe;
    out->frame_lost = service->frame_lost;
    out->channel17 = service->channel17;
    out->channel18 = service->channel18;
    out->frame_count = service->frame_count;
    out->decode_error_count = service->decode_error_count;
    out->uart_error_count = service->uart_error_count;
    out->last_frame_ms = service->last_frame_ms;
}

#if ECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION
static void close_pre_hv_window(void)
{
    /* CAN1, CAN2 and remote can each independently invalidate cold startup. */
    __atomic_store_n(&s_runtime.pre_hv_window_closed, 1U, __ATOMIC_RELEASE);
}

static bool drive_standstill_is_current(uint32_t now_ms)
{
    /* The commissioning freshness window is longer than the complete neutral
     * hold. A single pre-stop TPDO must not qualify an entire re-arm. Use the
     * existing post-command TPDO bound and coherent per-node reads, including
     * when the publishing CAN2 task itself has stalled. */
    if (!s_runtime.hardware_feedback.can2_motion_online) {
        return false;
    }
    for (uint8_t node = ECU_CANOPEN_DRIVE_FR_NODE_ID;
         node <= ECU_CANOPEN_DRIVE_RR_NODE_ID; ++node) {
        canopen_node_feedback_t feedback;
        if (!canopen_master_service_get_node_feedback(
                &s_runtime.can2_motion_canopen, node, &feedback) ||
            !feedback.feedback_fresh || feedback.fault_latched != 0U ||
            !control_snapshot_timestamp_is_fresh(
                now_ms, feedback.last_tpdo0_ms,
                ECU_STEER_REMOTE_COMMISSION_POST_COMMAND_TPDO_TIMEOUT_MS) ||
            feedback.actual_velocity_units > ECU_CAN2_ZERO_SPEED_VELOCITY_UNITS ||
            feedback.actual_velocity_units < -ECU_CAN2_ZERO_SPEED_VELOCITY_UNITS) {
            return false;
        }
    }
    return true;
}
#endif

static void publish_bms_status(void)
{
    const power_device_snapshot_t *power = &s_runtime.power_snapshot;
    bms_contactor_status_t status = BMS_STATUS_UNAVAILABLE;
    if (power->can1_online && power->bms_online && power->bms.valid) {
        status = power->bms.positive_contactor_closed && power->bms.negative_contactor_closed ?
                 BMS_CONTACTORS_CLOSED : BMS_CONTACTORS_NOT_READY;
    }
    bms_status_mailbox_publish(&s_runtime.bms_status_mailbox, &status, power->bms_last_rx_ms);
}

static bms_contactor_status_t current_bms_status(uint32_t now_ms)
{
    bms_contactor_status_t status;
    uint32_t received_ms;
    if (!bms_status_mailbox_read(&s_runtime.bms_status_mailbox, &status, &received_ms) ||
        !control_snapshot_timestamp_is_fresh(now_ms, received_ms, ECU_POWER_BMS_STATUS_TIMEOUT_MS)) {
        return BMS_STATUS_UNAVAILABLE;
    }
    return status;
}

static void build_remote_preconditions(const remote_input_snapshot_t *input,
                                       const remote_control_request_t *previous_remote,
                                       const vehicle_safety_snapshot_t *safety,
                                       remote_preconditions_t *out)
{
    memset(out, 0, sizeof(*out));
    out->link_online = previous_remote->link_state == REMOTE_LINK_ONLINE;
    out->arm_ready = previous_remote->arm_state == REMOTE_ARM_READY;
    out->estop_latched = safety->estop_latched;
    out->a_class_fault = safety->a_class_fault;
    out->zero_speed = s_runtime.hardware_feedback.zero_speed_confirmed;
    /* The board has no independent brake-applied input. This permission
     * is a software interlock only, never a physical brake observation. */
    out->standstill_permitted = false;
#if ECU_BUILD_PROFILE_STEER4_REMOTE_90
    /* V10 steering-only commissioning never enables drive velocity PDOs or ECU
     * brake outputs.  Allow the remote ESTOP latch to be reset on the bench even
     * when wheel-speed/brake-applied feedback is unavailable; motion output is
     * still limited to CAN2 Node5..8 steering RPDOs and remains gated by TPDO
     * feedback, RAM calibration and neutral entry.
     */
    out->zero_speed = true;
    out->standstill_permitted = true;
#endif
#if ECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION
    /* Only initial P/neutral authorization can precede drive feedback. Dropping
     * an HV request during an emergency must never reopen this exception. */
    if (previous_remote->high_voltage_enable_request ||
        s_runtime.final_command.high_voltage_enable ||
        s_runtime.final_command.high_voltage_feedback_ready ||
        s_runtime.executor.high_voltage_relay_latched) {
        close_pre_hv_window();
    }
    bool pre_hv_stationary_window =
        __atomic_load_n(&s_runtime.pre_hv_window_closed, __ATOMIC_ACQUIRE) == 0U &&
        input->gear == REMOTE_POS_CENTER &&
        input->steering == REMOTE_POS_CENTER &&
        input->throttle == REMOTE_POS_LOW &&
        !out->a_class_fault;
    out->standstill_permitted = pre_hv_stationary_window ||
        (out->zero_speed && drive_standstill_is_current(input->now_ms));
#endif
    out->brake_release_confirmed = s_runtime.hardware_feedback.brake_release_confirmed;
    /* The LOW switch band overlaps the proportional throttle start. */
    out->throttle_low = input->throttle == REMOTE_POS_LOW && input->throttle_per_mille == 0;
    out->steering_neutral = input->steering == REMOTE_POS_CENTER;
    out->adjustment_active = previous_remote->adjust_state != ADJUST_STATE_IDLE;
    out->active_transition = false;
    out->external_auto_request_valid = s_runtime.auto_request.valid;
    out->power_ready = s_runtime.hardware_feedback.power_ready;
    out->low_voltage_ok = s_runtime.hardware_feedback.low_voltage_ok;
    /* DCDC traffic alone is not permission to request the battery key. */
    out->can1_power_online = current_bms_status(input->now_ms) != BMS_STATUS_UNAVAILABLE;
    out->hydraulic_stopped = s_runtime.hardware_feedback.hydraulic_stopped;
    out->requested_gear = previous_remote->requested_gear;
    out->active_gear = previous_remote->active_gear;
}

static void refresh_can2_feedback(void)
{
    canopen_master_snapshot_t snapshot;
    bool all_drive_feedback_fresh = true;
    bool all_drive_zero_speed = true;

    canopen_master_service_get_snapshot(&s_runtime.can2_motion_canopen, &snapshot);
    s_runtime.hardware_feedback.can2_motion_online =
        snapshot.initialized && snapshot.can_normal;

    for (uint8_t node = ECU_CANOPEN_DRIVE_FR_NODE_ID;
         node <= ECU_CANOPEN_DRIVE_RR_NODE_ID;
         ++node) {
        const canopen_node_feedback_t *feedback = &snapshot.node_feedback[node];
        if (!feedback->feedback_fresh || feedback->fault_latched != 0U) {
            all_drive_feedback_fresh = false;
            all_drive_zero_speed = false;
            /* Check every other node too: motion on any wheel invalidates the
             * startup exception even if another drive is missing. */
        }
        if (feedback->actual_velocity_units >
                ECU_CAN2_ZERO_SPEED_VELOCITY_UNITS ||
            feedback->actual_velocity_units <
                -ECU_CAN2_ZERO_SPEED_VELOCITY_UNITS) {
            all_drive_zero_speed = false;
#if ECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION
            close_pre_hv_window();
#endif
        }
    }

#if ECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION
    /* Whole-vehicle commissioning has no independent brake-applied input.
     * Use fresh TPDO actual velocity from all four drive axes to decide
     * whether remote FSMs may treat the machine as stopped.  The tolerance is
     * intentionally ±3 motor rpm so harmless encoder jitter does not trap the
     * operator in an unresettable ESTOP or shift-precondition state.
     */
    s_runtime.hardware_feedback.zero_speed_confirmed =
        all_drive_feedback_fresh && all_drive_zero_speed;
#else
    (void)all_drive_feedback_fresh;
    (void)all_drive_zero_speed;
#endif
}

static void refresh_power_feedback(void)
{
    const ecu_hardware_config_t *config = ecu_hardware_config_default();
    power_device_get_snapshot(&s_runtime.power_device, &s_runtime.power_snapshot);
    publish_bms_status();
#if ECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION
    if (s_runtime.power_snapshot.high_voltage_requested ||
        (s_runtime.power_snapshot.bms.valid &&
         (s_runtime.power_snapshot.bms.positive_contactor_closed ||
          s_runtime.power_snapshot.bms.negative_contactor_closed))) {
        close_pre_hv_window();
    }
#endif

    if (config->power_protocol == ECU_POWER_PROTOCOL_DISABLED) {
        s_runtime.hardware_feedback.power_ready = false;
        s_runtime.hardware_feedback.low_voltage_ok = false;
        s_runtime.hardware_feedback.can1_power_online = false;
        return;
    }

    s_runtime.hardware_feedback.power_ready = s_runtime.power_snapshot.power_ready;
    s_runtime.hardware_feedback.low_voltage_ok = s_runtime.power_snapshot.low_voltage_ok;
    s_runtime.hardware_feedback.can1_power_online =
        s_runtime.power_snapshot.can1_online &&
        (s_runtime.power_snapshot.bms_online ||
         s_runtime.power_snapshot.dcdc48_online ||
         s_runtime.power_snapshot.dcdc12_online ||
         s_runtime.power_snapshot.dcac_online);
}

static bool bms_high_voltage_feedback_ready(uint32_t now_ms)
{
    return current_bms_status(now_ms) == BMS_CONTACTORS_CLOSED;
}

static void refresh_lift_hydraulic_feedback(void)
{
    canopen_master_snapshot_t snapshot;
    canopen_master_service_get_snapshot(&s_runtime.can3_lift_hydraulic_canopen, &snapshot);
    s_runtime.hardware_feedback.can3_lift_hydraulic_online =
        snapshot.initialized && snapshot.can_normal;
    s_runtime.hardware_feedback.hydraulic_stopped =
        !s_runtime.executor.last_command.hydraulic_enable;
}

static void refresh_local_io_feedback(void)
{
    /* These are physical/observed facts, not command echoes.  Brake-release
     * confirmation stays unavailable because the current ECU wiring has no
     * independent brake-applied/brake-released input.  In the explicit
     * whole-vehicle motion debug image, zero-speed confirmation is owned by the
     * CAN2 TPDO feedback path; do not clear it here after CAN2 has sampled all
     * four drive axes.
     */
    s_runtime.hardware_feedback.brake_release_confirmed = false;
#if !ECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION
    s_runtime.hardware_feedback.zero_speed_confirmed = false;
#endif
}

static int32_t float_to_centi(float value)
{
    float scaled = value * 100.0f;
    if (scaled > 2147483000.0f) {
        return 2147483000;
    }
    if (scaled < -2147483000.0f) {
        return -2147483000;
    }
    return (int32_t)scaled;
}

static int32_t float_to_milli(float value)
{
    float scaled = value * 1000.0f;
    if (scaled > 2147483000.0f) {
        return 2147483000;
    }
    if (scaled < -2147483000.0f) {
        return -2147483000;
    }
    return (int32_t)scaled;
}

static void build_runtime_monitor_snapshot(uint32_t now_ms,
                                           runtime_monitor_snapshot_t *out)
{
    remote_sbus_sample_t raw_sbus;
    remote_sbus_sample_t ppm_sbus;

    memset(out, 0, sizeof(*out));
    remote_sbus_sample_from_service(&s_runtime.sbus_snapshot, &raw_sbus);
    remote_sbus_mapper_build_ppm_sample(&raw_sbus, &ppm_sbus);
    out->now_ms = now_ms;
    out->executor_sequence = s_runtime.executor.applied_sequence;
    out->sbus_valid = s_runtime.sbus_snapshot.valid;
    out->sbus_connected = s_runtime.sbus_snapshot.connected;
    out->sbus_failsafe = s_runtime.sbus_snapshot.failsafe;
    out->sbus_frame_lost = s_runtime.sbus_snapshot.frame_lost;
    out->traction_quality = s_runtime.remote_request.traction_quality;
    out->sbus_channel17 = s_runtime.sbus_snapshot.channel17;
    out->sbus_channel18 = s_runtime.sbus_snapshot.channel18;
    for (uint32_t channel = 0U; channel < ECU_SBUS_CHANNEL_COUNT; ++channel) {
        out->sbus_channels[channel] = s_runtime.sbus_snapshot.channels[channel];
        out->sbus_ppm_channels[channel] = ppm_sbus.channels[channel];
    }
    out->sbus_frame_count = s_runtime.sbus_snapshot.frame_count;
    out->sbus_decode_error_count = s_runtime.sbus_snapshot.decode_error_count;
    out->sbus_uart_error_count = s_runtime.sbus_snapshot.uart_error_count;
    out->sbus_last_frame_ms = s_runtime.sbus_snapshot.last_frame_ms;

    canopen_master_service_get_snapshot(&s_runtime.can2_motion_canopen,
                                        &out->can2_canopen_snapshot);
    out->can2_canopen_initialized = out->can2_canopen_snapshot.initialized;
    out->canopen_command = out->can2_canopen_snapshot.last_command;
    canopen_master_service_get_snapshot(&s_runtime.can3_lift_hydraulic_canopen,
                                        &out->can3_canopen_snapshot);
    out->can3_canopen_initialized = out->can3_canopen_snapshot.initialized;

    can_bus_service_t can1_snapshot;
    can_bus_service_get_snapshot(&s_runtime.can1_power, &can1_snapshot);
    out->can1_tx_count = can1_snapshot.tx_count;
    out->can1_rx_count = can1_snapshot.rx_count;
    out->can1_error_count = can1_snapshot.error_count;
    out->can1_last_tx_id = can1_snapshot.last_tx_frame.id;
    out->can1_last_tx_size = can1_snapshot.last_tx_frame.size;
    out->can1_last_tx_extended = can1_snapshot.last_tx_frame.extended;
    out->can1_last_rx_id = can1_snapshot.last_rx_frame.id;
    out->can1_last_rx_size = can1_snapshot.last_rx_frame.size;
    out->can1_last_rx_extended = can1_snapshot.last_rx_frame.extended;
    memcpy(out->can1_last_rx_data,
           can1_snapshot.last_rx_frame.data,
           sizeof(out->can1_last_rx_data));

    can_bus_service_t can4_snapshot;
    commissioning_debug_get_can4_snapshot(&s_runtime.commissioning_debug,
                                          &can4_snapshot);
    out->can4_test_tx_count = can4_snapshot.tx_count;
    out->can4_test_rx_count = can4_snapshot.rx_count;
    out->can4_test_error_count = can4_snapshot.error_count;
    out->can4_test_rx_buffer_status = can4_snapshot.rx_buffer_status;
    out->can4_test_tx_rx_flags = can4_snapshot.tx_rx_flags;
    out->can4_test_error_flags = can4_snapshot.error_flags;
    out->can4_test_receive_error_count = can4_snapshot.receive_error_count;
    out->can4_test_transmit_error_count = can4_snapshot.transmit_error_count;
    out->can4_test_last_error_kind = can4_snapshot.last_error_kind;
    out->can4_test_last_tx_id = can4_snapshot.last_tx_frame.id;
    out->can4_test_last_tx_size = can4_snapshot.last_tx_frame.size;
    memcpy(out->can4_test_last_tx_data,
           can4_snapshot.last_tx_frame.data,
           sizeof(out->can4_test_last_tx_data));

    power_device_get_snapshot(&s_runtime.power_device, &out->power_snapshot);
    modbus_master_service_get_snapshot(&s_runtime.adc_modbus_master,
                                       &out->modbus_adc_master);
    out->analog_modbus_adc = s_runtime.analog_modbus_adc;
    out->hardware_feedback = s_runtime.hardware_feedback;
    out->link_state = s_runtime.remote_request.link_state;
    out->arm_state = s_runtime.remote_request.arm_state;
    out->estop_state = s_runtime.remote_request.estop_state;
    out->gear_state = s_runtime.remote_request.gear_state;
    out->power_state = s_runtime.remote_request.power_state;
    out->authority_state = s_runtime.remote_request.authority_state;
    out->power_on_block_mask =
        s_runtime.remote_request.power_on_block_mask;
    out->adjust_state = s_runtime.remote_request.adjust_state;
    out->remote_steer_per_mille = s_runtime.remote_request.steer_per_mille;
    out->remote_throttle_per_mille = s_runtime.remote_request.throttle_per_mille;
    out->remote_clearance_per_mille = s_runtime.remote_request.clearance_per_mille;
    out->remote_track_per_mille = s_runtime.remote_request.track_per_mille;
    out->steer_zero_calibration_request =
        s_runtime.remote_request.steer_zero_calibration_request;
    out->b1_zero_calibration_pressed_latched =
        s_runtime.remote_request.b1_zero_calibration_pressed_latched;
    out->b1_zero_calibration_raw_request =
        s_runtime.remote_request.b1_zero_calibration_raw_request;
    out->b1_zero_calibration_gate_blocked =
        s_runtime.remote_request.b1_zero_calibration_gate_blocked;
    out->b1_zero_calibration_press_count =
        s_runtime.remote_request.b1_zero_calibration_press_count;
    out->status_led_pattern = s_runtime.status_led.last_pattern;
    out->diagnostic = s_runtime.final_command.diagnostic;
    out->source = s_runtime.final_command.source;
    out->motion_mode = s_runtime.final_command.motion_mode;
    out->active_gear = s_runtime.final_command.active_gear;
    out->target_speed_milli_mps = float_to_milli(s_runtime.final_command.target_speed_mps);
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        out->target_steer_centi_deg[wheel] =
            float_to_centi(s_runtime.final_command.target_steer_deg[wheel]);
    }
    out->brake_release = s_runtime.final_command.brake_release;
    out->high_voltage_enable = s_runtime.final_command.high_voltage_enable;
    out->high_voltage_feedback_ready =
        s_runtime.final_command.high_voltage_feedback_ready;
    out->high_voltage_relay_latched =
        s_runtime.executor.high_voltage_relay_latched;
    out->commissioning_power_debug_active =
        s_runtime.commissioning_debug.power_debug_active;
    out->target_height_milli_mm =
        float_to_milli(s_runtime.final_command.target_height_mm);
    out->height_rate_milli_mm_s =
        float_to_milli(s_runtime.final_command.height_rate_mm_s);
    out->hydraulic_enable = s_runtime.final_command.hydraulic_enable;
    out->hydraulic_valve_mask = s_runtime.final_command.hydraulic_valve_mask;
    out->hydraulic_requested_valve_mask =
        s_runtime.executor.hydraulic_requested_valve_mask;
    out->hydraulic_applied_valve_mask =
        s_runtime.executor.hydraulic_applied_valve_mask;
    out->hydraulic_interlocked_valve_mask =
        s_runtime.executor.hydraulic_interlocked_valve_mask;
    out->hydraulic_valve_interlock_reject_count =
        s_runtime.executor.hydraulic_valve_interlock_reject_count;
    out->hydraulic_pump_state = s_runtime.executor.hydraulic_pump_state;
    out->hydraulic_pump_feedback_valid =
        s_runtime.executor.hydraulic_pump_feedback_valid;
    out->hydraulic_pump_actual_velocity_units =
        s_runtime.executor.hydraulic_pump_actual_velocity_units;
    out->hydraulic_pump_start_timeout_count =
        s_runtime.executor.hydraulic_pump_start_timeout_count;
    out->lift_interpolation_state =
        s_runtime.executor.lift_interpolation_state;
    out->lift_neutral_result = s_runtime.executor.lift_neutral_result;
    out->lift_requested_direction =
        s_runtime.executor.lift_requested_direction;
    out->lift_active_direction =
        s_runtime.executor.lift_active_direction;
    out->lift_feedback_fresh_mask =
        s_runtime.executor.lift_feedback_fresh_mask;
    out->lift_axis_fault_mask =
        s_runtime.executor.lift_axis_fault_mask;
    out->lift_enabled_mask = s_runtime.executor.lift_enabled_mask;
    out->lift_read_verified_mask = s_runtime.executor.lift_read_verified_mask;
    out->lift_start_blocked_mask = s_runtime.executor.lift_start_blocked_mask;
    out->lift_restart_requires_neutral = s_runtime.executor.lift_restart_requires_neutral;
    out->lift_preload_points_completed =
        s_runtime.executor.lift_preload_points_completed;
    out->lift_interpolation_queued_count =
        s_runtime.executor.lift_interpolation_queued_count;
    out->lift_interpolation_reject_count =
        s_runtime.executor.lift_interpolation_reject_count;
    out->lift_interpolation_failure_count =
        s_runtime.executor.lift_interpolation_failure_count;
    out->lift_interpolation_recovery_count =
        s_runtime.executor.lift_interpolation_recovery_count;
    out->lift_post_sync_feedback_retry_count =
        s_runtime.executor.lift_post_sync_feedback_retry_count;
    out->lift_post_sync_feedback_timeout_count =
        s_runtime.executor.lift_post_sync_feedback_timeout_count;
    out->lift_leveling_entry_count =
        s_runtime.executor.lift_leveling_entry_count;
    out->lift_leveling_complete_count =
        s_runtime.executor.lift_leveling_complete_count;
    out->lift_range_direction_reject_count =
        s_runtime.executor.lift_range_direction_reject_count;
    out->lift_sync_enable_count =
        s_runtime.executor.lift_sync_enable_count;
    out->lift_level_target_position_counts =
        s_runtime.executor.lift_level_target_position_counts;
    out->lift_level_stable_samples =
        s_runtime.executor.lift_level_stable_samples;
    out->lift_below_safe_range_mask =
        s_runtime.executor.lift_below_safe_range_mask;
    out->lift_above_safe_range_mask =
        s_runtime.executor.lift_above_safe_range_mask;
    out->lift_mechanical_range_invalid_mask =
        s_runtime.executor.lift_mechanical_range_invalid_mask;
    out->lift_running_spread_warning_count =
        s_runtime.executor.lift_running_spread_warning_count;
    out->lift_stream_planned_delta_counts =
        s_runtime.executor.lift_stream_planned_delta_counts;
    out->lift_running_spread_counts =
        s_runtime.executor.lift_running_spread_counts;
    out->lift_max_running_spread_counts =
        s_runtime.executor.lift_max_running_spread_counts;
    memcpy(out->lift_actual_position_counts,
           s_runtime.executor.lift_actual_position_counts,
           sizeof(out->lift_actual_position_counts));
    memcpy(out->lift_target_position_counts,
           s_runtime.executor.lift_target_position_counts,
           sizeof(out->lift_target_position_counts));
    out->steer_normal_pdo_allowed =
        s_runtime.executor.steer_normal_pdo_allowed;
    out->steer_safety_inhibited =
        s_runtime.executor.steer_safety_inhibited;
    out->steer_inhibit_reason =
        s_runtime.executor.steer_inhibit_reason;
    out->steer_safety_inhibit_count =
        s_runtime.executor.steer_safety_inhibit_count;
    out->steer_last_allowed_to_inhibited_ms =
        s_runtime.executor.steer_last_allowed_to_inhibited_ms;
    out->steer_safe_stop_pending =
        s_runtime.executor.steer_safe_stop_pending;
    out->steer_profile_setup_state =
        s_runtime.executor.steer_profile_setup_state;
    out->steer_profile_setup_axis =
        s_runtime.executor.steer_profile_setup_axis;
    out->steer_profile_setup_object =
        s_runtime.executor.steer_profile_setup_object;
    out->steer_profile_verified_mask =
        s_runtime.executor.steer_profile_verified_mask;
    out->steer_profile_setup_failure_count =
        s_runtime.executor.steer_profile_setup_failure_count;
    out->steer_commission_state =
        (uint8_t)s_runtime.executor.steer_commission_state;
    out->steer_commission_axis_mask =
        s_runtime.executor.steer_commission_axis_mask;
    out->steer_commission_nmt_sent_mask =
        s_runtime.executor.steer_commission_nmt_sent_mask;
    out->steer_commission_authorization_clear_count =
        s_runtime.executor.steer_commission_authorization_clear_count;
    out->steer_commission_post_command_tpdo_pending =
        s_runtime.executor.steer_commission_post_command_tpdo_pending;
    out->steer_commission_post_command_axis_mask =
        s_runtime.executor.steer_commission_post_command_axis_mask;
    out->steer_commission_post_command_missing_mask =
        s_runtime.executor.steer_commission_post_command_missing_mask;
    out->steer_commission_post_command_timeout_count =
        s_runtime.executor.steer_commission_post_command_timeout_count;
    out->can2_realtime_transient_recovery_count =
        s_runtime.executor.can2_realtime_transient_recovery_count;
    out->can2_realtime_consecutive_failure_count =
        s_runtime.executor.can2_realtime_consecutive_failure_count;
    out->can2_realtime_last_recovery_ms =
        s_runtime.executor.can2_realtime_last_recovery_ms;
    out->can2_node_recovery_pending_mask =
        s_runtime.executor.can2_node_recovery_pending_mask;
    out->can2_stale_feedback_mask =
        s_runtime.executor.can2_stale_feedback_mask;
    out->can2_partial_group_recovery_active =
        s_runtime.executor.can2_partial_group_recovery_active;
    out->can2_recovery_steer_sync_pending =
        s_runtime.executor.can2_recovery_steer_sync_pending;
    out->can2_partial_group_recovery_count =
        s_runtime.executor.can2_partial_group_recovery_count;
    out->can2_stop_phase = s_runtime.executor.can2_stop_phase;
    out->can2_stop_awaiting_nodes = s_runtime.executor.can2_stop_awaiting_nodes;
    /* Read the counter and mask from one CAN2 publication, without masking interrupts. */
    uint32_t retry_event = __atomic_load_n(&s_runtime.executor.steer_endpoint_retry_event,
                                            __ATOMIC_ACQUIRE);
    out->steer_endpoint_retry_mask = (uint8_t)retry_event;
    out->steer_endpoint_retry_count = retry_event >> 8;
    out->can2_reference_uncertain = s_runtime.executor.can2_reference_uncertain;
    out->can2_command_stale_count = s_runtime.executor.can2_command_stale_count;
    out->presteer_drive_hold_active =
        s_runtime.executor.presteer_drive_hold_active;
    out->presteer_target_reached =
        s_runtime.executor.presteer_target_reached;
    out->track_assist_steer_approximately_ready =
        s_runtime.executor.track_assist_steer_approximately_ready;
    out->track_assist_overspeed_mask =
        s_runtime.executor.track_assist_overspeed_mask;
    out->track_assist_feedback_invalid_mask =
        s_runtime.executor.track_assist_feedback_invalid_mask;
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        out->drive_last_command_kind[wheel] =
            s_runtime.executor.drive_last_command_kind[wheel];
        out->drive_last_enable_requested[wheel] =
            s_runtime.executor.drive_last_enable_requested[wheel];
        out->drive_last_current_10ma[wheel] =
            s_runtime.executor.drive_last_current_10ma[wheel];
    }
    out->drive_group_complete_count =
        s_runtime.executor.drive_group_complete_count;
    out->drive_group_failure_count =
        s_runtime.executor.drive_group_failure_count;
    out->presteer_mode =
        s_runtime.executor.presteer_mode;
    out->presteer_missing_axis_mask =
        s_runtime.executor.presteer_missing_axis_mask;
    out->presteer_timeout_count =
        s_runtime.executor.presteer_timeout_count;
    out->steer_zero_calibration_state =
        s_runtime.executor.steer_zero_calibration_state;
    out->steer_zero_calibration_done_mask =
        s_runtime.executor.steer_zero_calibration_done_mask;
    out->steer_zero_calibration_fault_mask =
        s_runtime.executor.steer_zero_calibration_fault_mask;
    out->steer_zero_calibration_request_count =
        s_runtime.executor.steer_zero_calibration_request_count;
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        out->steer_zero_calibration_midpoint_counts[wheel] =
            s_runtime.executor.steer_zero_calibration_midpoint_counts[wheel];
        out->steer_zero_calibration_peak_current_10ma[wheel] =
            s_runtime.executor.steer_zero_calibration_peak_current_10ma[wheel];
    }
    out->steer_transition_active =
        s_runtime.executor.steer_transition_active;
    out->steer_transition_completed =
        s_runtime.executor.steer_transition_completed;
    out->steer_transition_rejected_stale_feedback =
        s_runtime.executor.steer_transition_rejected_stale_feedback;
    out->steer_transition_id =
        s_runtime.executor.steer_transition_id;
    out->steer_transition_feedback_fresh_mask =
        s_runtime.executor.steer_transition_feedback_fresh_mask;
    out->steer_transition_moving_axis_mask =
        s_runtime.executor.steer_transition_moving_axis_mask;
    out->steer_transition_max_distance_counts =
        s_runtime.executor.steer_transition_max_distance_counts;
    for (uint32_t wheel = 0U; wheel < ECU_WHEEL_COUNT; ++wheel) {
        out->steer_transition_actual_counts[wheel] =
            s_runtime.executor.steer_transition_actual_counts[wheel];
        out->steer_transition_output_counts[wheel] =
            s_runtime.executor.steer_transition_output_counts[wheel];
        out->steer_transition_error_counts[wheel] =
            s_runtime.executor.steer_transition_error_counts[wheel];
    }
    out->steer_calibration_ram_override_sequence =
        g_ecu_steer_calibration_override.sequence;
    out->steer_calibration_ram_override_enabled =
        g_ecu_steer_calibration_override.magic ==
            ECU_STEER_CALIBRATION_OVERRIDE_MAGIC &&
        g_ecu_steer_calibration_override.enable;
    out->steer_calibration_ram_override_valid =
        motion_device_get_effective_steer_calibration(
            ecu_hardware_config_default(),
            ECU_STEER_REMOTE_COMMISSION_AXIS_MASK_ALL,
            out->steer_effective_calibration,
            NULL);
    out->power_result = s_runtime.executor.power_result;
    out->motion_result = s_runtime.executor.motion_result;
    out->lift_hydraulic_result = s_runtime.executor.lift_hydraulic_result;
    out->local_io_result = s_runtime.executor.local_io_result;
    out->warning_light_result = s_runtime.executor.warning_light_result;
}

static status_led_pattern_t select_status_led_pattern(void)
{
    /* Red must mean "do not move because of a hard safety condition", not just
     * "a commissioning peripheral is absent".  SBUS timeout/failsafe still
     * clamps every actuator through the safety manager, but the LED reports it
     * as NO_REMOTE so a bench ECU with no transmitter does not look dead.
     */
    bool hard_fault = s_runtime.safety_snapshot.a_class_fault;
    if (hard_fault) {
        return STATUS_LED_PATTERN_FATAL;
    }

    bool operator_estop =
        s_runtime.remote_request.estop_source == ECU_ESTOP_SOURCE_CH13;
    if (operator_estop) {
        return STATUS_LED_PATTERN_ESTOP;
    }

    if (s_runtime.remote_request.link_state != REMOTE_LINK_ONLINE) {
        return STATUS_LED_PATTERN_NO_REMOTE;
    }

    bool communication_warning =
        !s_runtime.hardware_feedback.can1_power_online ||
        !s_runtime.hardware_feedback.can2_motion_online ||
        !s_runtime.hardware_feedback.can3_lift_hydraulic_online ||
        s_runtime.adc_modbus_master.snapshot.error_count != 0U ||
        s_runtime.warning_light_modbus_master.snapshot.error_count != 0U;
    if (communication_warning) {
        return STATUS_LED_PATTERN_WARNING;
    }

    bool active_output =
        s_runtime.final_command.high_voltage_enable ||
        s_runtime.final_command.brake_release ||
        s_runtime.final_command.hydraulic_enable ||
        s_runtime.final_command.target_speed_mps != 0.0f;
    if (active_output) {
        return STATUS_LED_PATTERN_ACTIVE;
    }

    return STATUS_LED_PATTERN_READY;
}

static bool can3_lift_realtime_window_active(void)
{
    switch ((lift_interpolation_state_t)s_runtime.executor.lift_interpolation_state) {
    case LIFT_INTERPOLATION_STATE_PRELOADING:
    case LIFT_INTERPOLATION_STATE_TRIGGERING:
    case LIFT_INTERPOLATION_STATE_RUNNING:
    case LIFT_INTERPOLATION_STATE_SOFT_STOP:
    case LIFT_INTERPOLATION_STATE_READY_TO_SWITCH_ON:
    case LIFT_INTERPOLATION_STATE_SWITCHING_ON:
    case LIFT_INTERPOLATION_STATE_ENABLING_OPERATION:
    case LIFT_INTERPOLATION_STATE_LEVELING:
    case LIFT_INTERPOLATION_STATE_STARVATION_CLEARING:
    case LIFT_INTERPOLATION_STATE_STOPPING:
        return true;
    default:
        return false;
    }
}

const ecu_task_descriptor_t *ecu_cpu0_task_descriptor(ecu_cpu0_task_id_t task_id)
{
    return task_id < ECU_TASK_CPU0_COUNT ? &s_cpu0_tasks[task_id] : 0;
}

void ecu_task_safety_supervisor_step(uint32_t now_ms)
{
    ecu_runtime_init_once(now_ms);
    remote_control_request_t remote_request;
    uint32_t remote_timestamp_ms = 0U;
    bool remote_fresh = remote_request_mailbox_read(
                            &s_runtime.remote_request_mailbox,
                            &remote_request,
                            &remote_timestamp_ms) &&
                        control_snapshot_timestamp_is_fresh(
                            now_ms,
                            remote_timestamp_ms,
                            ECU_REMOTE_REQUEST_STALE_TIMEOUT_MS);
    if (!remote_fresh) {
        memset(&remote_request, 0, sizeof(remote_request));
        remote_request.link_state = REMOTE_LINK_OFFLINE;
        remote_request.estop_state = REMOTE_ESTOP_LATCHED;
        remote_request.estop_source = ECU_ESTOP_SOURCE_SBUS_TIMEOUT;
        remote_request.diagnostic = DIAG_REMOTE_ESTOP_SBUS_TIMEOUT;
    }
    s_runtime.safety_snapshot.estop_latched =
        remote_request.estop_state != REMOTE_ESTOP_CLEAR;
    s_runtime.safety_snapshot.sbus_failsafe =
        remote_request.link_state == REMOTE_LINK_FAILSAFE || !remote_fresh;
    s_runtime.safety_snapshot.controlled_stop_active =
        s_runtime.safety_snapshot.estop_latched ||
        s_runtime.safety_snapshot.sbus_failsafe;
    s_runtime.safety_snapshot.shutdown_protect_active =
        remote_request.orderly_shutdown_request;
    s_runtime.safety_snapshot.zero_speed_confirmed =
        s_runtime.hardware_feedback.zero_speed_confirmed;
    s_runtime.safety_snapshot.brake_release_allowed =
        !s_runtime.safety_snapshot.a_class_fault &&
        !s_runtime.safety_snapshot.estop_latched &&
        !s_runtime.safety_snapshot.sbus_failsafe;
    s_runtime.safety_snapshot.primary_diag = remote_request.diagnostic;
    safety_snapshot_mailbox_publish(&s_runtime.safety_snapshot_mailbox,
                                    &s_runtime.safety_snapshot,
                                    now_ms);
}

void ecu_task_can2_motion_step(uint32_t now_ms)
{
    ecu_runtime_init_once(now_ms);

    /* Read the safety decision before draining any old group: the pump can
     * transmit an entire group, including its trigger SYNC, in one pass. */
    (void)vehicle_command_executor_flush_can2_motion(&s_runtime.executor,
                                                     &s_runtime.can2_motion_canopen,
                                                     now_ms);
    canopen_master_service_process_realtime_pdo(&s_runtime.can2_motion_canopen,
                                                now_ms);
    bool zero_calibration_active =
        s_runtime.executor.steer_zero_calibration_state !=
            (uint8_t)MOTION_STEER_ZERO_CAL_IDLE;
    /* Homing setup and rollback are the only intentional runtime SDO write
     * workflow on CAN2.  Suspend optional cyclic uploads while it owns CAN2;
     * an upload already in flight is allowed to finish, after which queued
     * calibration downloads have strict priority in the CANopen service. */
    canopen_master_service_set_periodic_sdo_enabled(
        &s_runtime.can2_motion_canopen,
        !zero_calibration_active);
    for (uint8_t pass = 0U;
         pass < ECU_CANOPEN_REALTIME_PDO_PUMP_PASSES;
         ++pass) {
        canopen_master_service_process_realtime_pdo(
            &s_runtime.can2_motion_canopen,
            now_ms);
    }
    canopen_master_service_process_background(&s_runtime.can2_motion_canopen,
                                              now_ms);
    if (!zero_calibration_active) {
        commissioning_debug_scan_can2(&s_runtime.commissioning_debug,
                                      &s_runtime.can2_motion_canopen,
                                      now_ms);
    }
    refresh_can2_feedback();
}

void ecu_task_remote_manager_step(uint32_t now_ms)
{
    ecu_runtime_init_once(now_ms);

    const ecu_config_t *config = ecu_config_default();
    remote_sbus_sample_t raw_sbus;
    remote_sbus_sample_t remote_sbus;
    remote_input_snapshot_t remote_input;
    remote_preconditions_t preconditions;
    vehicle_safety_snapshot_t safety_snapshot;
    uint32_t safety_timestamp_ms = 0U;

    sbus_service_poll(&s_runtime.sbus, now_ms);
    sbus_service_get_snapshot(&s_runtime.sbus, &s_runtime.sbus_snapshot);
    remote_sbus_sample_from_service(&s_runtime.sbus_snapshot, &raw_sbus);
    remote_sbus_mapper_build_ppm_sample(&raw_sbus, &remote_sbus);
    remote_sbus_mapper_build_input(&s_runtime.remote_sbus_mapper,
                                   &remote_sbus,
                                   config,
                                   now_ms,
                                   &remote_input);
    if (!safety_snapshot_mailbox_read(&s_runtime.safety_snapshot_mailbox,
                                      &safety_snapshot,
                                      &safety_timestamp_ms) ||
        !control_snapshot_timestamp_is_fresh(
            now_ms,
            safety_timestamp_ms,
            ECU_SAFETY_SNAPSHOT_STALE_TIMEOUT_MS)) {
        memset(&safety_snapshot, 0, sizeof(safety_snapshot));
        safety_snapshot.a_class_fault = true;
        safety_snapshot.estop_latched = true;
        safety_snapshot.primary_diag = DIAG_A_CLASS_FAULT;
    }
    build_remote_preconditions(&remote_input,
                               &s_runtime.remote_request,
                               &safety_snapshot,
                               &preconditions);
    remote_manager_update(&s_runtime.remote_manager,
                          &remote_input,
                          &preconditions,
                          config);
    remote_manager_get_request(&s_runtime.remote_manager, &s_runtime.remote_request);
    remote_request_mailbox_publish(&s_runtime.remote_request_mailbox,
                                   &s_runtime.remote_request,
                                   now_ms);
}

void ecu_task_vehicle_control_step(uint32_t now_ms)
{
    ecu_runtime_init_once(now_ms);
    remote_control_request_t remote_request;
    vehicle_safety_snapshot_t safety_snapshot;
    uint32_t remote_timestamp_ms = 0U;
    uint32_t safety_timestamp_ms = 0U;
    vehicle_executor_io_t executor_io = {
        .can2_motion_canopen = &s_runtime.can2_motion_canopen,
        .can3_lift_hydraulic_canopen = &s_runtime.can3_lift_hydraulic_canopen,
        .dio = &s_runtime.dio,
        .warning_light_uart = &s_runtime.rs485_2_hw,
        .warning_light_modbus = &s_runtime.warning_light_modbus_master,
    };

    bool remote_valid = remote_request_mailbox_read(
                            &s_runtime.remote_request_mailbox,
                            &remote_request,
                            &remote_timestamp_ms) &&
                        control_snapshot_timestamp_is_fresh(
                            now_ms,
                            remote_timestamp_ms,
                            ECU_REMOTE_REQUEST_STALE_TIMEOUT_MS);
    bool safety_valid = safety_snapshot_mailbox_read(
                            &s_runtime.safety_snapshot_mailbox,
                            &safety_snapshot,
                            &safety_timestamp_ms) &&
                        control_snapshot_timestamp_is_fresh(
                            now_ms,
                            safety_timestamp_ms,
                            ECU_SAFETY_SNAPSHOT_STALE_TIMEOUT_MS);
    if (!remote_valid) {
        memset(&remote_request, 0, sizeof(remote_request));
        remote_request.estop_state = REMOTE_ESTOP_LATCHED;
    }
    if (!safety_valid) {
        memset(&safety_snapshot, 0, sizeof(safety_snapshot));
        safety_snapshot.a_class_fault = true;
        safety_snapshot.estop_latched = true;
        safety_snapshot.controlled_stop_active = true;
        safety_snapshot.primary_diag = DIAG_A_CLASS_FAULT;
    }
    command_arbiter_update(&remote_request,
                           &s_runtime.auto_request,
                           &safety_snapshot,
                           now_ms,
                           &s_runtime.final_command);
    safety_manager_apply(&safety_snapshot, &s_runtime.final_command);
    (void)commissioning_debug_apply_power_request(&s_runtime.commissioning_debug,
                                                  &safety_snapshot,
                                                  &s_runtime.final_command,
                                                  now_ms);
    /* high_voltage_enable is a logical request; servo and accessory output must
     * wait for measured BMS contactor feedback.  This prevents the motion task
     * from enabling drives during the gap between operator request and actual
     * high-voltage bus availability.  Relay-box wiring v1.5 assigns MOS6 to
     * the battery-key high-voltage request output; MOS8 remains reserved.
     */
    s_runtime.final_command.high_voltage_feedback_ready =
        bms_high_voltage_feedback_ready(now_ms);
#if ECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION
    /* Even one contactor closes the cold-start exception permanently. If
     * the key is off, acquire real standstill feedback in the disabled state
     * instead of waiting for the second contactor before polling CAN2. */
    s_runtime.final_command.can2_feedback_required =
        !s_runtime.final_command.high_voltage_enable &&
        __atomic_load_n(&s_runtime.pre_hv_window_closed, __ATOMIC_ACQUIRE) != 0U;
#endif
    safety_manager_guard_adjustment(&s_runtime.adjust_neutral_seen, &remote_request,
                                    &s_runtime.final_command);
    (void)vehicle_command_executor_apply(&s_runtime.executor, &executor_io,
                                         &s_runtime.final_command, now_ms);
    vehicle_state_publish(&s_runtime.vehicle_state,
                          now_ms,
                          &safety_snapshot,
                          &s_runtime.final_command);
}

void ecu_task_can1_power_step(uint32_t now_ms)
{
    ecu_runtime_init_once(now_ms);
    const ecu_hardware_config_t *hardware_config = ecu_hardware_config_default();
    can_bus_hw_poll_can1_rx(&s_runtime.can1_power);
    power_device_process_rx(&s_runtime.power_device,
                            &s_runtime.can1_power,
                            hardware_config,
                            now_ms);
    s_runtime.executor.power_result =
        power_device_apply(&s_runtime.power_device,
                           &s_runtime.can1_power,
                           hardware_config,
                           s_runtime.final_command.high_voltage_enable,
                           now_ms);
    refresh_power_feedback();
}

void ecu_task_can3_lift_hydraulic_step(uint32_t now_ms)
{
    ecu_runtime_init_once(now_ms);
    canopen_master_service_process_realtime_pdo(&s_runtime.can3_lift_hydraulic_canopen,
                                                now_ms);
    (void)vehicle_command_executor_flush_can3_lift_hydraulic(
        &s_runtime.executor,
        &s_runtime.can3_lift_hydraulic_canopen,
        now_ms);
    for (uint8_t pass = 0U;
         pass < ECU_CANOPEN_REALTIME_PDO_PUMP_PASSES;
         ++pass) {
        canopen_master_service_process_realtime_pdo(
            &s_runtime.can3_lift_hydraulic_canopen,
            now_ms);
    }
    const bool lift_realtime_window_active = can3_lift_realtime_window_active();
    canopen_master_service_set_periodic_sdo_enabled(
        &s_runtime.can3_lift_hydraulic_canopen,
        !lift_realtime_window_active);
    /* Lift RPDO groups already append their own common SYNC.  Emit a periodic
     * feedback SYNC only while the realtime lane is idle; otherwise a second
     * SYNC could consume an extra interpolation-buffer point. */
    if (canopen_master_service_realtime_pdo_idle(
            &s_runtime.can3_lift_hydraulic_canopen) &&
        !lift_realtime_window_active &&
        (uint32_t)(now_ms -
            s_runtime.can3_lift_hydraulic_canopen.snapshot.last_sync_tx_ms) >=
            ECU_CANOPEN_LIFT_INTERPOLATION_PERIOD_MS &&
        canopen_master_service_send_feedback_sync(
            &s_runtime.can3_lift_hydraulic_canopen, now_ms)) {
        s_runtime.last_can3_feedback_sync_ms = now_ms;
    }
    if (!lift_realtime_window_active ||
        s_runtime.can3_lift_hydraulic_canopen.sdo_download_active ||
        s_runtime.can3_lift_hydraulic_canopen.sdo_active ||
        s_runtime.can3_lift_hydraulic_canopen.command_queue_count != 0U) {
        canopen_master_service_process_background(&s_runtime.can3_lift_hydraulic_canopen,
                                                  now_ms);
    }
    if (!lift_realtime_window_active) {
        commissioning_debug_scan_can3(&s_runtime.commissioning_debug,
                                      &s_runtime.can3_lift_hydraulic_canopen,
                                      now_ms);
    }
    commissioning_debug_process_can4_physical_test(&s_runtime.commissioning_debug,
                                                   now_ms);
    refresh_lift_hydraulic_feedback();
}

void ecu_task_io_service_step(uint32_t now_ms)
{
    ecu_runtime_init_once(now_ms);
    const ecu_hardware_config_t *hardware_config = ecu_hardware_config_default();
    (void)vehicle_command_executor_flush_local_io(&s_runtime.executor,
                                                  &s_runtime.dio);
    analog_modbus_device_process(&s_runtime.analog_modbus_adc,
                                 &s_runtime.adc_modbus_master,
                                 &s_runtime.rs485_1_hw,
                                 &s_runtime.analog_inputs,
                                 hardware_config,
                                 now_ms);
    analog_input_service_get_snapshot(&s_runtime.analog_inputs, &s_runtime.analog_snapshot);
    refresh_local_io_feedback();
}

void ecu_task_diag_cpu0_step(uint32_t now_ms)
{
    ecu_runtime_init_once(now_ms);
    (void)ipc_snapshot_publish(&s_runtime.cpu0_snapshot,
                               &s_runtime.vehicle_state,
                               sizeof(s_runtime.vehicle_state),
                               now_ms);
    status_led_service_update(&s_runtime.status_led,
                              select_status_led_pattern(),
                              now_ms);
#if ECU_ENABLE_DEBUG_MONITOR
    if ((now_ms - s_runtime.last_debug_monitor_ms) >= ECU_DEBUG_MONITOR_PERIOD_MS) {
        runtime_monitor_snapshot_t monitor_snapshot;
        s_runtime.last_debug_monitor_ms = now_ms;
        build_runtime_monitor_snapshot(now_ms, &monitor_snapshot);
        runtime_monitor_print_cpu0(&monitor_snapshot);
    }
#endif
}

void ecu_task_cpu1_service_step(uint32_t now_ms)
{
    (void)now_ms;
}
