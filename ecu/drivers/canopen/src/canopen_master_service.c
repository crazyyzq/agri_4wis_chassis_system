#include "canopen_master_service.h"

#include <errno.h>
#include <stddef.h>
#include <string.h>

#include "FreeRTOS.h"
#include "board.h"
#include "ecu_config.h"
#include "hpm_common.h"
#include "hpm_canopen.h"
#include "hpm_interrupt.h"
#include "semphr.h"
#include "task.h"
#include "user_config.h"
#include "OD.h"

uint16_t CO_CANrxMsg_readIdent(CO_CANrxMsg_t *rxMsg);
extern const struct can_driver_api hpm_can_driver_api;

#define CANOPEN_MASTER_CAN2_INDEX (0U)
#define CANOPEN_MASTER_CAN3_INDEX (1U)
#define CANOPEN_MASTER_FIRST_HB_TIME_MS (0U)
#define CANOPEN_MASTER_SDO_SERVER_TIMEOUT_MS (1000U)
#define CANOPEN_MASTER_SDO_CLIENT_TIMEOUT_MS (500U)
#define CANOPEN_MASTER_NMT_CONTROL (CO_NMT_ERR_ON_ERR_REG | CO_ERR_REG_GENERIC_ERR | CO_ERR_REG_COMMUNICATION)
#define CANOPEN_MASTER_PDO_TX_COMPLETE_POLL_US (300U)
#define CANOPEN_MASTER_SYNC_COB_ID (0x080U)
#define CANOPEN_MASTER_EMCY_BASE (0x080U)
#define CANOPEN_MASTER_EMCY_RANGE_MASK (0x780U)
#define CANOPEN_MASTER_SDO_RESPONSE_MASK (0x780U)
#define CANOPEN_MASTER_HEARTBEAT_BASE (0x700U)
#define CANOPEN_MASTER_HEARTBEAT_RANGE_MASK (0x7F0U)
#define ECU_CANOPEN_TPDO0_RANGE_MASK (0x7F0U)
#define ECU_CANOPEN_TPDO_EXACT_MASK (0x7FFU)
/* The minimal DS301 OD intentionally keeps local CANopen objects small, but
 * motion commissioning needs extra library-owned RX observers for CAN2
 * Node1..8 and CAN3 Node9..13 TPDO0/TPDO1.  Expand the CANopenNode RX array in
 * project code after CO_CANinit() and before CO_CANopenInit(); do not add a raw
 * CAN fallback.
 */
/* HPM6750 classic CAN exposes at most 16 hardware filters.  The CPU0 target
 * disables unused CANopen TIME and LSS objects, leaving 15 filters in use on
 * CAN2 after the EMCY observer is added and one hardware slot in reserve. */
#define CANOPEN_MASTER_RX_OBSERVER_CAPACITY (16U)
#define CANOPEN_MASTER_OD_ENTRY_CAPACITY (48U)

typedef struct {
    uint16_t index;
    uint8_t subindex;
} canopen_master_sdo_query_t;

static const canopen_master_sdo_query_t s_sdo_queries[] = {
    { ECU_CANOPEN_OBJ_DEVICE_TYPE, 0U },
    { ECU_CANOPEN_OBJ_ERROR_REGISTER, 0U },
    { ECU_CANOPEN_OBJ_IDENTITY, 1U },
    { ECU_CANOPEN_OBJ_IDENTITY, 2U },
    { ECU_CANOPEN_OBJ_IDENTITY, 3U },
    { ECU_CANOPEN_OBJ_IDENTITY, 4U },
    { ECU_CANOPEN_OBJ_STATUSWORD, 0U },
    { ECU_CANOPEN_OBJ_MODES_OF_OPERATION_DISPLAY, 0U }
};

static bool debug_command_to_nmt(canopen_master_debug_command_t command,
                                 CO_NMT_command_t *out);
static void steer_tpdo_rx_callback(void *object, void *message);
static void heartbeat_rx_callback(void *object, void *message);
static void emcy_rx_callback(void *object, void *message);
static void complete_in_flight_sync(canopen_master_service_t *service,
                                    uint32_t now_ms);

/* HPM SDK CO_driver.c reports driver errors through this symbol. The service
 * selects the active stack before calling any CANopenNode API that may use it.
 */
CO_t *co;

static CO_t *s_canopen[CANOPEN_MASTER_BUS_COUNT];
static struct can_driver_api s_bus_driver[CANOPEN_MASTER_BUS_COUNT];
static SemaphoreHandle_t s_canopen_lock;
static struct canopen_context s_canopen_context[CANOPEN_MASTER_BUS_COUNT];
static CO_CANrx_t s_canopen_rx_observer_storage[CANOPEN_MASTER_BUS_COUNT]
                                               [CANOPEN_MASTER_RX_OBSERVER_CAPACITY];
/* CO_new() allocates one independent CANopenNode instance per bus, but the
 * generated global OD contains mutable extension pointers.  Clone the OD entry
 * table before either stack is initialized so CAN2 and CAN3 cannot overwrite
 * each other's NMT/SDO/SYNC extensions.  Application data objects remain
 * shared and read-only in normal master operation; only extension ownership is
 * bus-specific here.
 */
static OD_entry_t s_bus_od_entries[CANOPEN_MASTER_BUS_COUNT]
                                      [CANOPEN_MASTER_OD_ENTRY_CAPACITY];
static OD_t s_bus_od[CANOPEN_MASTER_BUS_COUNT];
static bool s_bus_od_prepared;
hpm_can_config_t hpm_canopen_config[MAX_CANOPEN_DEVICE] = {0};
hpm_can_data_t hpm_canopen_data[MAX_CANOPEN_DEVICE] = {0};
struct device hpm_canopen_dev[MAX_CANOPEN_DEVICE] = {0};
volatile hpm_master_receive_buf_t canopen_rx_buf = {0};
ATTR_PLACE_AT_NONCACHEABLE_BSS
volatile canopen_master_debug_control_t g_canopen_master_debug_control;

static uint32_t canopen_isr_now_ms(void)
{
    return (uint32_t)(xTaskGetTickCountFromISR() * portTICK_PERIOD_MS);
}

static uint32_t canopen_reader_now_ms(const canopen_master_service_t *service)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    }
    return service != NULL ? service->callback_now_ms : 0U;
}

static can_info_t s_can_info[CANOPEN_MASTER_BUS_COUNT] = {
    {
        .can_base = BOARD_CAN2_BASE,
        .irq_num = BOARD_CAN2_IRQn,
        .priority = ECU_SBUS_UART_IRQ_PRIORITY,
    },
    {
        .can_base = BOARD_CAN3_BASE,
        .irq_num = BOARD_CAN3_IRQn,
        .priority = ECU_SBUS_UART_IRQ_PRIORITY,
    }
};

static volatile uint32_t s_canopen_pdo_tx_complete_count[CANOPEN_MASTER_BUS_COUNT];

static int32_t canopen_read_le_i32(const uint8_t *data)
{
    return (int32_t)((uint32_t)data[0] |
                     ((uint32_t)data[1] << 8) |
                     ((uint32_t)data[2] << 16) |
                     ((uint32_t)data[3] << 24));
}

static uint16_t canopen_read_le_u16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static uint32_t canopen_read_le_u32_exact(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static int16_t canopen_read_le_i16(const uint8_t *data)
{
    return (int16_t)canopen_read_le_u16(data);
}

/* SDK 1.11 assigns a new hardware filter number from the table length.
 * Removing an interior entry moves the last filter (our EMCY observer) into
 * that hole without changing its number. The next add reuses that number;
 * a second SDO setup then removes EMCY. Both operations also reset live CAN.
 *
 * Reserve one physical 0x580..0x5ff slot for the lifetime of each controller.
 * CANopenNode still rebinds the exact 11-bit software filter on every setup.
 * Identify the client by its RX object, not COB-ID: the disabled OD client
 * initially requests ID zero, just like the unrelated NMT consumer.
 */
static const CO_CANrx_t *sdo_client_rx_slot(const struct device *dev)
{
    for (uint8_t bus = 0U; bus < CANOPEN_MASTER_BUS_COUNT; ++bus) {
        if (dev != &hpm_canopen_dev[bus] || s_canopen[bus] == NULL) {
            continue;
        }
        const CO_SDOclient_t *client = s_canopen[bus]->SDOclient;
        const CO_CANmodule_t *module = s_canopen[bus]->CANmodule;
        if (client != NULL && module != NULL && client->CANdevRx == module &&
            module->rxArray != NULL && client->CANdevRxIdx < module->rxSize) {
            const CO_CANrx_t *slot = &module->rxArray[client->CANdevRxIdx];
            return slot->object == client ? slot : NULL;
        }
    }
    return NULL;
}

/* SDK 1.11 may return 0 instead of a negative error if can_init fails.
 * Verify the newly installed callback rather than treating slot 0 as ACK. */
static int install_bus_rx_filter(const struct device *dev, can_rx_callback_t callback,
                                 void *context, const struct can_filter *filter)
{
    const hpm_can_data_t *data = dev->data;
    const uint32_t expected = data->can_filter_count;
    const int id = hpm_can_driver_api.add_rx_filter(dev, callback, context, filter);
    if (id < 0 || (uint32_t)id != expected || expected >= data->can_filter_count ||
        data->rx_cb[id] != callback || data->rx_cb_arg[id] != context) {
        return -ENOSPC; /* The HPM port recognizes only this failure return. */
    }
    return id;
}

static int add_bus_rx_filter(const struct device *dev, can_rx_callback_t callback,
                             void *context, const struct can_filter *filter)
{
    const CO_CANrx_t *slot = sdo_client_rx_slot(dev);
    if (slot == NULL || slot->ident != filter->id || slot->mask != filter->mask) {
        return install_bus_rx_filter(dev, callback, context, filter);
    }
    if (filter->flags != 0U || filter->mask != CAN_STD_ID_MASK ||
        (filter->id != 0U && (filter->id <= CO_CAN_ID_SDO_SRV ||
                              filter->id >= CO_CAN_ID_SDO_CLI))) {
        return -ENOSPC;
    }
    int id = slot->filter_id;
    if (id == -ENOSPC) {
        const struct can_filter range = {
            .id = CO_CAN_ID_SDO_SRV, .mask = CANOPEN_MASTER_SDO_RESPONSE_MASK
        };
        id = install_bus_rx_filter(dev, callback, context, &range);
    }
    const hpm_can_data_t *data = dev->data;
    if (id < 0 || (uint32_t)id >= data->can_filter_count ||
        data->filter_list[id].index != (uint32_t)id ||
        data->filter_list[id].code != CO_CAN_ID_SDO_SRV ||
        data->filter_list[id].mask != ~CANOPEN_MASTER_SDO_RESPONSE_MASK ||
        data->rx_cb[id] != callback || data->rx_cb_arg[id] != context) {
        return -ENOSPC;
    }
    return id;
}

static void remove_bus_rx_filter(const struct device *dev, int filter_id)
{
    const CO_CANrx_t *slot = sdo_client_rx_slot(dev);
    if (slot == NULL || slot->filter_id != filter_id) {
        hpm_can_driver_api.remove_rx_filter(dev, filter_id);
    }
}

static void expand_canopen_rx_observer_capacity(canopen_master_service_t *service)
{
    if (service == NULL || service->can_index >= CANOPEN_MASTER_BUS_COUNT ||
        co == NULL || co->CANmodule == NULL ||
        co->CANmodule->rxArray == NULL ||
        co->CANmodule->rxSize >= CANOPEN_MASTER_RX_OBSERVER_CAPACITY) {
        return;
    }

    CO_CANrx_t *expanded =
        &s_canopen_rx_observer_storage[service->can_index][0];
    uint16_t old_size = co->CANmodule->rxSize;
    for (uint16_t i = 0U; i < CANOPEN_MASTER_RX_OBSERVER_CAPACITY; ++i) {
        if (i < old_size) {
            expanded[i] = co->CANmodule->rxArray[i];
        } else {
            memset(&expanded[i], 0, sizeof(expanded[i]));
            expanded[i].filter_id = -ENOSPC;
        }
    }

    co->CANrx = expanded;
    co->CANmodule->rxArray = expanded;
    co->CANmodule->rxSize = CANOPEN_MASTER_RX_OBSERVER_CAPACITY;
}

static void begin_feedback_write(canopen_node_feedback_t *feedback)
{
    if (feedback == NULL) {
        return;
    }

    uint32_t sequence =
        __atomic_load_n(&feedback->feedback_sequence, __ATOMIC_ACQUIRE);
    sequence++;
    if ((sequence & 1U) == 0U) {
        sequence++;
    }
    __atomic_store_n(&feedback->feedback_sequence,
                     sequence,
                     __ATOMIC_RELEASE);
}

static void end_feedback_write(canopen_node_feedback_t *feedback)
{
    if (feedback == NULL) {
        return;
    }

    uint32_t sequence =
        __atomic_load_n(&feedback->feedback_sequence, __ATOMIC_ACQUIRE);
    sequence++;
    if ((sequence & 1U) != 0U) {
        sequence++;
    }
    __atomic_store_n(&feedback->feedback_sequence,
                     sequence,
                     __ATOMIC_RELEASE);
}

static void note_canopen_tx_flags_from_isr(uint8_t can_index)
{
    if (can_index >= CANOPEN_MASTER_BUS_COUNT) {
        return;
    }

    uint8_t tx_rx_flags = can_get_tx_rx_flags(s_can_info[can_index].can_base);
    if ((tx_rx_flags & CAN_EVENT_TX_PRIMARY_BUF) != 0U) {
        /* Only the primary TX buffer is used by the realtime PDO scheduler.
         * The SDK IRQ handler clears this flag, so the service records it
         * before handing control to CANopenNode's HAL.
         */
        s_canopen_pdo_tx_complete_count[can_index]++;
    }
}

SDK_DECLARE_EXT_ISR_M(BOARD_CAN2_IRQn, canopen_master_service_can2_isr)
void canopen_master_service_can2_isr(void)
{
    note_canopen_tx_flags_from_isr(CANOPEN_MASTER_CAN2_INDEX);
    canopen_irq_handler((struct device *)&hpm_canopen_dev[CANOPEN_MASTER_CAN2_INDEX]);
}

SDK_DECLARE_EXT_ISR_M(BOARD_CAN3_IRQn, canopen_master_service_can3_isr)
void canopen_master_service_can3_isr(void)
{
    note_canopen_tx_flags_from_isr(CANOPEN_MASTER_CAN3_INDEX);
    canopen_irq_handler((struct device *)&hpm_canopen_dev[CANOPEN_MASTER_CAN3_INDEX]);
}

static uint8_t bus_to_index(canopen_master_bus_t bus)
{
    return bus == CANOPEN_MASTER_BUS_CAN3 ?
           (uint8_t)CANOPEN_MASTER_CAN3_INDEX :
           (uint8_t)CANOPEN_MASTER_CAN2_INDEX;
}

static void select_stack(const canopen_master_service_t *service)
{
    if (service != NULL && service->can_index < CANOPEN_MASTER_BUS_COUNT) {
        co = s_canopen[service->can_index];
    }
}

static void canopen_master_lock_init_once(void)
{
    taskENTER_CRITICAL();
    if (s_canopen_lock == NULL) {
        s_canopen_lock = xSemaphoreCreateMutex();
    }
    taskEXIT_CRITICAL();
}

static bool canopen_master_lock(void)
{
    canopen_master_lock_init_once();
    if (s_canopen_lock == NULL) {
        return false;
    }
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        return true;
    }
    /* CAN2/CAN3 are high-priority periodic owners.  Background SDO/NMT work is
     * retryable, so a busy peer bus must defer this cycle rather than block a
     * realtime task indefinitely.
     */
    return xSemaphoreTake(s_canopen_lock, 0U) == pdTRUE;
}

static bool prepare_bus_object_dictionaries(void)
{
    if (s_bus_od_prepared) {
        return true;
    }
    if (OD == NULL || OD->list == NULL ||
        OD->size > CANOPEN_MASTER_OD_ENTRY_CAPACITY) {
        return false;
    }

    for (uint8_t bus = 0U; bus < CANOPEN_MASTER_BUS_COUNT; ++bus) {
        memcpy(s_bus_od_entries[bus],
               OD->list,
               (size_t)OD->size * sizeof(OD_entry_t));
        for (uint16_t index = 0U; index < OD->size; ++index) {
            s_bus_od_entries[bus][index].extension = NULL;
        }
        s_bus_od[bus].size = OD->size;
        s_bus_od[bus].list = &s_bus_od_entries[bus][0];
    }
    s_bus_od_prepared = true;
    return true;
}

static bool primary_tx_idle(const canopen_master_service_t *service)
{
    return service != NULL &&
           service->can_index < CANOPEN_MASTER_BUS_COUNT &&
           !can_is_primary_transmit_buffer_full(
               s_can_info[service->can_index].can_base);
}

static void canopen_master_unlock(void)
{
    if (s_canopen_lock != NULL &&
        xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        (void)xSemaphoreGive(s_canopen_lock);
    }
}

static bool canopen_master_service_request_nmt_locked(canopen_master_service_t *service,
                                                      uint8_t node_id,
                                                      canopen_master_debug_command_t command)
{
    CO_NMT_command_t nmt_command = CO_NMT_NO_COMMAND;

    if (service == NULL || co == NULL || !service->snapshot.initialized ||
        node_id == 0U || !debug_command_to_nmt(command, &nmt_command)) {
        return false;
    }

    CO_ReturnError_t result = CO_NMT_sendCommand(co->NMT, nmt_command, node_id);
    if (result == CO_ERROR_NO) {
        service->snapshot.nmt_command_count++;
        service->snapshot.last_error = 0;
        return true;
    }

    service->snapshot.command_error_count++;
    service->snapshot.last_error = (int32_t)result;
    return false;
}

static uint32_t elapsed_us_since(uint32_t now_ms, uint32_t *previous_ms)
{
    uint32_t elapsed_ms = 1U;
    if (*previous_ms != 0U) {
        elapsed_ms = now_ms - *previous_ms;
        if (elapsed_ms == 0U) {
            elapsed_ms = 1U;
        }
    }
    *previous_ms = now_ms;
    return elapsed_ms * 1000U;
}

static void note_error(canopen_master_service_t *service, int32_t error)
{
    service->snapshot.state = CANOPEN_MASTER_STATE_ERROR;
    service->snapshot.last_error = error;
}

static uint32_t read_le_u32(const uint8_t *data, size_t size)
{
    uint32_t value = 0U;
    size_t limit = size < sizeof(value) ? size : sizeof(value);
    for (size_t i = 0U; i < limit; ++i) {
        value |= ((uint32_t)data[i]) << (8U * i);
    }
    return value;
}

static void write_le_value(uint8_t *data, uint8_t size, int32_t value)
{
    uint32_t raw = (uint32_t)value;
    for (uint8_t i = 0U; i < size; ++i) {
        data[i] = (uint8_t)((raw >> (8U * i)) & 0xFFU);
    }
}

static bool valid_sdo_size(uint8_t size)
{
    return size == 1U || size == 2U || size == 4U;
}

static bool canopen_master_sdo_write_index_is_denylisted(uint16_t index)
{
    return index == ECU_CANOPEN_OBJ_RPDO1_COMM_PARAM ||
           index == ECU_CANOPEN_OBJ_RPDO1_MAPPING ||
           index == ECU_CANOPEN_OBJ_RPDO2_COMM_PARAM ||
           index == ECU_CANOPEN_OBJ_RPDO2_MAPPING ||
           index == ECU_CANOPEN_OBJ_RPDO3_COMM_PARAM ||
           index == ECU_CANOPEN_OBJ_RPDO3_MAPPING ||
           index == ECU_CANOPEN_OBJ_RPDO4_COMM_PARAM ||
           index == ECU_CANOPEN_OBJ_RPDO4_MAPPING ||
           index == ECU_CANOPEN_OBJ_TPDO1_COMM_PARAM ||
           index == ECU_CANOPEN_OBJ_TPDO1_MAPPING ||
           index == ECU_CANOPEN_OBJ_TPDO2_COMM_PARAM ||
           index == ECU_CANOPEN_OBJ_TPDO2_MAPPING ||
           index == ECU_CANOPEN_OBJ_STORE_PARAMETERS ||
           index == ECU_CANOPEN_OBJ_DENY_PROGRAM_CONTROL_OUTPUT_STATES;
}

static bool canopen_master_sdo_write_allowed(uint16_t index)
{
    if (canopen_master_sdo_write_index_is_denylisted(index)) {
        return false;
    }

#if ECU_ENABLE_MAINTENANCE_SDO_WRITES
    return true;
#else
    /* Production builds still deny maintenance/NVM/PDO remapping writes, but
     * runtime CiA-402 setup objects are required to put hydraulic lift axes in
     * interpolated-position mode and to enable/disable drives deterministically.
     */
    return index == ECU_CANOPEN_OBJ_CONTROLWORD ||
           index == ECU_CANOPEN_OBJ_MODES_OF_OPERATION ||
           index == ECU_CANOPEN_OBJ_BC_INTERPOLATION_OPTION ||
           index == ECU_CANOPEN_OBJ_INTERPOLATION_TIME_PERIOD ||
           index == ECU_CANOPEN_OBJ_INTERPOLATION_MODE ||
           index == ECU_CANOPEN_OBJ_INTERPOLATION_BUFFER_CLEAR ||
           index == ECU_CANOPEN_OBJ_PROFILE_VELOCITY ||
           index == ECU_CANOPEN_OBJ_PROFILE_ACCELERATION ||
           index == ECU_CANOPEN_OBJ_PROFILE_DECELERATION ||
           index == ECU_CANOPEN_OBJ_FOLLOWING_ERROR_WINDOW ||
           index == ECU_CANOPEN_OBJ_COMMAND_CURRENT_RAMP ||
           index == ECU_CANOPEN_OBJ_FAULT_LATCHED;
#endif
}

static bool canopen_master_sdo_write_requires_order(uint16_t index)
{
    /* CiA 402 control-word writes encode state transitions.  A sequence such as
     * shutdown -> switch on -> enable operation must reach the drive exactly in
     * that order; replacing it with only the final value can leave a drive in
     * Switch On Disabled.
     *
     * PDO mapping also contains value-dependent state transitions: map count
     * must be written to zero before new map entries are written, then restored
     * to the final count.  Coalescing those writes would silently leave the old
     * mapping active, which is unacceptable for the realtime steering RPDO.
     */
    return index == ECU_CANOPEN_OBJ_CONTROLWORD ||
           index == ECU_CANOPEN_OBJ_MODES_OF_OPERATION ||
           index == ECU_CANOPEN_OBJ_INTERPOLATION_TIME_PERIOD ||
           index == ECU_CANOPEN_OBJ_INTERPOLATION_MODE ||
           index == ECU_CANOPEN_OBJ_INTERPOLATION_BUFFER_CLEAR ||
           index == ECU_CANOPEN_OBJ_RPDO1_COMM_PARAM ||
           index == ECU_CANOPEN_OBJ_RPDO1_MAPPING ||
           index == ECU_CANOPEN_OBJ_RPDO2_COMM_PARAM ||
           index == ECU_CANOPEN_OBJ_RPDO2_MAPPING ||
           index == ECU_CANOPEN_OBJ_RPDO3_COMM_PARAM ||
           index == ECU_CANOPEN_OBJ_RPDO3_MAPPING ||
           index == ECU_CANOPEN_OBJ_RPDO4_COMM_PARAM ||
           index == ECU_CANOPEN_OBJ_RPDO4_MAPPING;
}

static bool debug_command_to_nmt(canopen_master_debug_command_t command,
                                 CO_NMT_command_t *out)
{
    if (out == NULL) {
        return false;
    }

    switch (command) {
    case CANOPEN_MASTER_DEBUG_COMMAND_NMT_PRE_OPERATIONAL:
        *out = CO_NMT_ENTER_PRE_OPERATIONAL;
        return true;
    case CANOPEN_MASTER_DEBUG_COMMAND_NMT_OPERATIONAL:
        *out = CO_NMT_ENTER_OPERATIONAL;
        return true;
    case CANOPEN_MASTER_DEBUG_COMMAND_NMT_STOPPED:
        *out = CO_NMT_ENTER_STOPPED;
        return true;
    case CANOPEN_MASTER_DEBUG_COMMAND_NMT_RESET_NODE:
        *out = CO_NMT_RESET_NODE;
        return true;
    case CANOPEN_MASTER_DEBUG_COMMAND_NMT_RESET_COMMUNICATION:
        *out = CO_NMT_RESET_COMMUNICATION;
        return true;
    default:
        return false;
    }
}

static bool pdo_group_state_is_terminal(canopen_master_pdo_group_state_t state)
{
    return state == CANOPEN_MASTER_PDO_GROUP_STATE_COMPLETE ||
           state == CANOPEN_MASTER_PDO_GROUP_STATE_FAILED ||
           state == CANOPEN_MASTER_PDO_GROUP_STATE_CANCELLED;
}

static void record_pdo_group_result(canopen_master_service_t *service,
                                    uint32_t group_sequence,
                                    canopen_master_pdo_group_state_t state)
{
    if (service == NULL || group_sequence == 0U ||
        !pdo_group_state_is_terminal(state)) {
        return;
    }

    for (uint8_t i = 0U;
         i < CANOPEN_MASTER_PDO_RESULT_HISTORY_CAPACITY;
         ++i) {
        if (service->pdo_result_history_sequence[i] == group_sequence) {
            service->pdo_result_history_state[i] = (uint8_t)state;
            service->snapshot.last_pdo_terminal_group_sequence = group_sequence;
            service->snapshot.last_pdo_terminal_group_state = (uint8_t)state;
            return;
        }
    }

    uint8_t slot = service->pdo_result_history_next;
    service->pdo_result_history_sequence[slot] = group_sequence;
    service->pdo_result_history_state[slot] = (uint8_t)state;
    service->pdo_result_history_next = (uint8_t)(
        (slot + 1U) % CANOPEN_MASTER_PDO_RESULT_HISTORY_CAPACITY);
    service->snapshot.last_pdo_terminal_group_sequence = group_sequence;
    service->snapshot.last_pdo_terminal_group_state = (uint8_t)state;
}

static void sync_pdo_group_snapshot(canopen_master_service_t *service)
{
    if (service == NULL) {
        return;
    }

    service->snapshot.pdo_group_sequence = service->active_pdo_group_sequence;
    service->snapshot.pdo_group_state = (uint8_t)service->active_pdo_group_state;
    service->snapshot.pdo_expected_frames = service->active_pdo_expected_frames;
    service->snapshot.pdo_submitted_frames = service->active_pdo_submitted_frames;
    service->snapshot.pdo_tx_complete_frames = service->active_pdo_tx_complete_frames;
    service->snapshot.pdo_failed_frames = service->active_pdo_failed_frames;
    service->snapshot.pdo_in_flight_frames = service->active_pdo_in_flight_frames;
    service->snapshot.pdo_arm_complete_frames = service->active_pdo_arm_complete_frames;
    service->snapshot.pdo_trigger_complete_frames = service->active_pdo_trigger_complete_frames;
    service->snapshot.pdo_arm_frame_count =
        service->active_pdo_group_descriptor.arm_frame_count;
    service->snapshot.pdo_trigger_frame_count =
        service->active_pdo_group_descriptor.trigger_frame_count;
    service->snapshot.pdo_axis_mask =
        service->active_pdo_group_descriptor.axis_mask;
    service->snapshot.pdo_position_group =
        service->active_pdo_group_descriptor.position_group;
    record_pdo_group_result(service,
                            service->active_pdo_group_sequence,
                            service->active_pdo_group_state);
}

static bool pdo_group_is_active(const canopen_master_service_t *service)
{
    if (service == NULL || service->active_pdo_group_sequence == 0U) {
        return false;
    }

    return service->active_pdo_group_state == CANOPEN_MASTER_PDO_GROUP_STATE_QUEUED ||
           service->active_pdo_group_state == CANOPEN_MASTER_PDO_GROUP_STATE_ARM_IN_FLIGHT ||
           service->active_pdo_group_state == CANOPEN_MASTER_PDO_GROUP_STATE_TRIGGER_IN_FLIGHT;
}

static void begin_pdo_group(canopen_master_service_t *service,
                            uint32_t group_sequence,
                            uint8_t expected_frames,
                            const canopen_master_pdo_group_descriptor_t *descriptor)
{
    if (service == NULL || group_sequence == 0U || expected_frames == 0U) {
        return;
    }

    canopen_master_pdo_group_descriptor_t default_descriptor = {
        .expected_frames = expected_frames,
        .arm_frame_count = expected_frames,
        .trigger_frame_count = 0U,
        .axis_mask = 0U,
        .position_group = false,
        .sync_after_arm = false,
        .sync_after_trigger = false
    };

    service->active_pdo_group_sequence = group_sequence;
    service->active_pdo_group_state = CANOPEN_MASTER_PDO_GROUP_STATE_QUEUED;
    service->active_pdo_expected_frames = expected_frames;
    service->active_pdo_submitted_frames = 0U;
    service->active_pdo_tx_complete_frames = 0U;
    service->active_pdo_failed_frames = 0U;
    service->active_pdo_in_flight_frames = 0U;
    service->active_pdo_arm_complete_frames = 0U;
    service->active_pdo_trigger_complete_frames = 0U;
    service->active_pdo_cancel_requested = false;
    service->active_pdo_cancel_after_inflight = false;
    service->active_pdo_trigger_started = false;
    service->active_pdo_arm_sync_sent = false;
    service->active_pdo_trigger_sync_sent = false;
    service->active_pdo_trigger_complete_frames_at_cancel = 0U;
    service->active_pdo_group_descriptor =
        descriptor != NULL ? *descriptor : default_descriptor;
    sync_pdo_group_snapshot(service);
}

static bool pdo_phase_is_arm(canopen_master_pdo_phase_t phase)
{
    return phase == CANOPEN_MASTER_PDO_PHASE_STEER_ARM ||
           phase == CANOPEN_MASTER_PDO_PHASE_NODE5_POSITION_ARM ||
           phase == CANOPEN_MASTER_PDO_PHASE_DRIVE_VELOCITY ||
           phase == CANOPEN_MASTER_PDO_PHASE_DRIVE_CURRENT ||
           phase == CANOPEN_MASTER_PDO_PHASE_LIFT_INTERPOLATION_POINT ||
           phase == CANOPEN_MASTER_PDO_PHASE_LIFT_INTERPOLATION_TRIGGER ||
           phase == CANOPEN_MASTER_PDO_PHASE_HYDRAULIC_PUMP_VELOCITY;
}

static bool pdo_phase_is_trigger(canopen_master_pdo_phase_t phase)
{
    return phase == CANOPEN_MASTER_PDO_PHASE_STEER_TRIGGER ||
           phase == CANOPEN_MASTER_PDO_PHASE_NODE5_POSITION_TRIGGER;
}

static bool can_accept_pdo_group(const canopen_master_service_t *service,
                                 uint32_t group_sequence)
{
    if (service == NULL || group_sequence == 0U) {
        return false;
    }

    return !pdo_group_is_active(service) ||
           service->active_pdo_group_sequence == group_sequence;
}

static void cancel_queued_pdo_group(canopen_master_service_t *service,
                                    uint32_t group_sequence);

static uint32_t next_offline_backoff_ms(uint32_t current_ms)
{
    if (current_ms < ECU_OFFLINE_BACKOFF_MIN_MS) {
        return ECU_OFFLINE_BACKOFF_MIN_MS;
    }
    if (current_ms < ECU_OFFLINE_BACKOFF_STEP1_MS) {
        return ECU_OFFLINE_BACKOFF_STEP1_MS;
    }
    if (current_ms < ECU_OFFLINE_BACKOFF_STEP2_MS) {
        return ECU_OFFLINE_BACKOFF_STEP2_MS;
    }
    return ECU_OFFLINE_BACKOFF_MAX_MS;
}

static bool make_debug_sdo_request(const canopen_master_service_t *service,
                                   const canopen_master_debug_control_t *control,
                                   canopen_master_sdo_write_request_t *out)
{
    if (service == NULL || control == NULL || out == NULL) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->node_id = control->node_id != 0U ?
                   control->node_id :
                   service->snapshot.remote_node_id;

    switch (control->command) {
    case CANOPEN_MASTER_DEBUG_COMMAND_SDO_WRITE_CONTROLWORD:
        out->index = ECU_CANOPEN_OBJ_CONTROLWORD;
        out->size = 2U;
        out->value = (int32_t)control->controlword;
        return true;
    case CANOPEN_MASTER_DEBUG_COMMAND_SDO_WRITE_MODE:
        out->index = ECU_CANOPEN_OBJ_MODES_OF_OPERATION;
        out->size = 1U;
        out->value = (int32_t)control->mode;
        return true;
    case CANOPEN_MASTER_DEBUG_COMMAND_SDO_WRITE_TARGET_POSITION:
        out->index = ECU_CANOPEN_OBJ_TARGET_POSITION;
        out->size = 4U;
        out->value = control->target_position;
        return true;
    case CANOPEN_MASTER_DEBUG_COMMAND_SDO_WRITE_TARGET_VELOCITY:
        out->index = ECU_CANOPEN_OBJ_TARGET_VELOCITY;
        out->size = 4U;
        out->value = control->target_velocity;
        return true;
    case CANOPEN_MASTER_DEBUG_COMMAND_SDO_WRITE_TARGET_TORQUE:
        out->index = ECU_CANOPEN_OBJ_COMMAND_CURRENT;
        out->size = 2U;
        out->value = (int32_t)control->target_torque;
        return true;
    case CANOPEN_MASTER_DEBUG_COMMAND_SDO_WRITE_GENERIC:
        out->index = control->index;
        out->subindex = control->subindex;
        out->size = control->size;
        out->value = control->value;
        return out->index != 0U && valid_sdo_size(out->size);
    default:
        return false;
    }
}

static bool pop_queued_sdo(canopen_master_service_t *service,
                           canopen_master_sdo_write_request_t *out)
{
    bool ok = false;

    if (service == NULL || out == NULL) {
        return false;
    }

    taskENTER_CRITICAL();
    if (service->command_queue_count > 0U) {
        *out = service->command_queue[service->command_queue_tail];
        service->command_queue_tail =
            (uint8_t)((service->command_queue_tail + 1U) %
                      CANOPEN_MASTER_COMMAND_QUEUE_CAPACITY);
        service->command_queue_count--;
        service->snapshot.queued_command_count = service->command_queue_count;
        ok = true;
    }
    taskEXIT_CRITICAL();
    return ok;
}

static bool pop_queued_sdo_read(canopen_master_service_t *service,
                                canopen_master_sdo_read_request_t *out)
{
    bool ok = false;

    if (service == NULL || out == NULL) {
        return false;
    }

    taskENTER_CRITICAL();
    if (service->read_queue_count > 0U) {
        *out = service->read_queue[service->read_queue_tail];
        service->read_queue_tail =
            (uint8_t)((service->read_queue_tail + 1U) %
                      CANOPEN_MASTER_READ_QUEUE_CAPACITY);
        service->read_queue_count--;
        ok = true;
    }
    taskEXIT_CRITICAL();
    return ok;
}

static bool request_sdo_write_impl(canopen_master_service_t *service,
                                   uint8_t node_id,
                                   uint16_t index,
                                   uint8_t subindex,
                                   uint8_t size,
                                   int32_t value,
                                   bool calibration_position_write_allowed)
{
    canopen_master_sdo_write_request_t request;

    if (service == NULL || !service->snapshot.initialized ||
        node_id == 0U || index == 0U || !valid_sdo_size(size)) {
        return false;
    }
    if (!canopen_master_sdo_write_allowed(index) &&
        !(calibration_position_write_allowed &&
          index == ECU_CANOPEN_OBJ_ACTUAL_POSITION &&
          subindex == 0U && size == 4U)) {
        service->snapshot.dropped_command_count++;
        service->snapshot.command_error_count++;
        service->snapshot.last_download_index = index;
        service->snapshot.last_download_subindex = subindex;
        service->snapshot.last_download_size = size;
        service->snapshot.last_download_value = value;
        service->snapshot.last_error = -1;
        return false;
    }

    request.node_id = node_id;
    request.index = index;
    request.subindex = subindex;
    request.size = size;
    request.value = value;
    request.preserve_order = canopen_master_sdo_write_requires_order(index);

    taskENTER_CRITICAL();
    if (service->downloads_inhibited) {
        taskEXIT_CRITICAL();
        return false;
    }
    for (uint8_t i = 0U; i < service->command_queue_count; ++i) {
        uint8_t slot = (uint8_t)((service->command_queue_tail + i) %
                                 CANOPEN_MASTER_COMMAND_QUEUE_CAPACITY);
        canopen_master_sdo_write_request_t *queued =
            &service->command_queue[slot];
        if (queued->node_id == node_id &&
            queued->index == index &&
            queued->subindex == subindex) {
            /* Preserve-order SDOs are state-machine edges, not idempotent
             * settings.  Even two equal values can be separated by other PDO
             * or SDO phases in a device-level sequence, so never coalesce them.
             */
            if (queued->preserve_order || request.preserve_order) {
                continue;
            }
            *queued = request;
            taskEXIT_CRITICAL();
            return true;
        }
    }

    if (service->command_queue_count >= CANOPEN_MASTER_COMMAND_QUEUE_CAPACITY) {
        service->snapshot.dropped_command_count++;
        taskEXIT_CRITICAL();
        return false;
    }

    service->command_queue[service->command_queue_head] = request;
    service->command_queue_head =
        (uint8_t)((service->command_queue_head + 1U) %
                  CANOPEN_MASTER_COMMAND_QUEUE_CAPACITY);
    service->command_queue_count++;
    service->snapshot.queued_command_count = service->command_queue_count;
    taskEXIT_CRITICAL();
    return true;
}

bool canopen_master_service_request_sdo_write(canopen_master_service_t *service,
                                              uint8_t node_id,
                                              uint16_t index,
                                              uint8_t subindex,
                                              uint8_t size,
                                              int32_t value)
{
    return request_sdo_write_impl(service,
                                  node_id,
                                  index,
                                  subindex,
                                  size,
                                  value,
                                  false);
}

bool canopen_master_service_request_calibration_position_zero(
    canopen_master_service_t *service,
    uint8_t node_id)
{
    return request_sdo_write_impl(service,
                                  node_id,
                                  ECU_CANOPEN_OBJ_ACTUAL_POSITION,
                                  0U,
                                  4U,
                                  0,
                                  true);
}

bool canopen_master_service_request_calibration_position_restore(
    canopen_master_service_t *service,
    uint8_t node_id,
    int32_t position_counts)
{
    return request_sdo_write_impl(service,
                                  node_id,
                                  ECU_CANOPEN_OBJ_ACTUAL_POSITION,
                                  0U,
                                  4U,
                                  position_counts,
                                  true);
}

bool canopen_master_service_request_sdo_read(canopen_master_service_t *service,
                                             uint8_t node_id,
                                             uint16_t index,
                                             uint8_t subindex)
{
    canopen_master_sdo_read_request_t request;

    if (service == NULL || !service->snapshot.initialized ||
        node_id == 0U || index == 0U) {
        return false;
    }

    request.node_id = node_id;
    request.index = index;
    request.subindex = subindex;

    taskENTER_CRITICAL();
    for (uint8_t i = 0U; i < service->read_queue_count; ++i) {
        uint8_t slot = (uint8_t)((service->read_queue_tail + i) %
                                 CANOPEN_MASTER_READ_QUEUE_CAPACITY);
        canopen_master_sdo_read_request_t *queued = &service->read_queue[slot];
        if (queued->node_id == node_id &&
            queued->index == index &&
            queued->subindex == subindex) {
            taskEXIT_CRITICAL();
            return true;
        }
    }

    if (service->read_queue_count >= CANOPEN_MASTER_READ_QUEUE_CAPACITY) {
        service->snapshot.dropped_command_count++;
        taskEXIT_CRITICAL();
        return false;
    }

    service->read_queue[service->read_queue_head] = request;
    service->read_queue_head =
        (uint8_t)((service->read_queue_head + 1U) %
                  CANOPEN_MASTER_READ_QUEUE_CAPACITY);
    service->read_queue_count++;
    taskEXIT_CRITICAL();
    return true;
}

bool canopen_master_service_request_nmt(canopen_master_service_t *service,
                                        uint8_t node_id,
                                        canopen_master_debug_command_t command)
{
    if (service == NULL || !service->snapshot.initialized ||
        node_id == 0U ||
        !canopen_master_service_realtime_pdo_idle(service) ||
        !primary_tx_idle(service)) {
        return false;
    }

    if (!canopen_master_lock()) {
        return false;
    }
    select_stack(service);
    if (co == NULL) {
        canopen_master_unlock();
        return false;
    }

    bool result = canopen_master_service_request_nmt_locked(service, node_id, command);
    canopen_master_unlock();
    return result;
}

bool canopen_master_service_queue_pdo(canopen_master_service_t *service,
                                      uint16_t cob_id,
                                      const uint8_t *data,
                                      uint8_t size,
                                      uint8_t node_id,
                                      uint32_t group_sequence,
                                      canopen_master_pdo_phase_t phase)
{
    canopen_master_pdo_request_t request;

    if (service == NULL || data == NULL || size > CAN_MAX_DLC ||
        !service->snapshot.initialized || !service->snapshot.can_normal ||
        service->can_index >= CANOPEN_MASTER_BUS_COUNT ||
        cob_id == 0U || (cob_id & 0xF800U) != 0U ||
        group_sequence == 0U || phase == CANOPEN_MASTER_PDO_PHASE_NONE) {
        return false;
    }

    memset(&request, 0, sizeof(request));
    request.cob_id = cob_id;
    request.size = size;
    request.node_id = node_id;
    request.group_sequence = group_sequence;
    request.phase = phase;
    memcpy(request.data, data, size);

    taskENTER_CRITICAL();
    if (!can_accept_pdo_group(service, group_sequence)) {
        service->snapshot.pdo_dropped_count++;
        service->snapshot.pdo_group_conflict_drop_count++;
        service->snapshot.last_pdo_failed_reason =
            (uint8_t)CANOPEN_MASTER_PDO_FAIL_GROUP_CONFLICT;
        taskEXIT_CRITICAL();
        return false;
    }
    if (service->pdo_queue_count >= CANOPEN_MASTER_PDO_QUEUE_CAPACITY) {
        service->snapshot.pdo_dropped_count++;
        service->snapshot.pdo_queue_full_drop_count++;
        service->snapshot.last_pdo_failed_reason =
            (uint8_t)CANOPEN_MASTER_PDO_FAIL_QUEUE_FULL;
        taskEXIT_CRITICAL();
        return false;
    }
    if (!pdo_group_is_active(service)) {
        begin_pdo_group(service, group_sequence, 1U, NULL);
    }
    service->pdo_queue[service->pdo_queue_head] = request;
    service->pdo_queue_head =
        (uint8_t)((service->pdo_queue_head + 1U) % CANOPEN_MASTER_PDO_QUEUE_CAPACITY);
    service->pdo_queue_count++;
    service->snapshot.pdo_queued_count = service->pdo_queue_count;
    taskEXIT_CRITICAL();
    return true;
}

static bool pdo_request_is_valid(const canopen_master_pdo_request_t *request)
{
    return request != NULL &&
           request->size <= CAN_MAX_DLC &&
           request->cob_id != 0U &&
           (request->cob_id & 0xF800U) == 0U &&
           request->group_sequence != 0U &&
           request->phase != CANOPEN_MASTER_PDO_PHASE_NONE;
}

static bool pdo_group_descriptor_is_valid(const canopen_master_pdo_group_descriptor_t *descriptor,
                                          uint8_t count)
{
    if (descriptor == NULL) {
        return true;
    }

    return descriptor->expected_frames == count &&
           descriptor->expected_frames != 0U &&
           (uint8_t)(descriptor->arm_frame_count +
                     descriptor->trigger_frame_count) == descriptor->expected_frames &&
           (!descriptor->sync_after_trigger || descriptor->trigger_frame_count != 0U) &&
           (!descriptor->sync_after_arm || descriptor->arm_frame_count != 0U);
}

bool canopen_master_service_queue_pdo_batch_with_descriptor(
    canopen_master_service_t *service,
    const canopen_master_pdo_request_t *requests,
    uint8_t count,
    const canopen_master_pdo_group_descriptor_t *descriptor)
{
    if (service == NULL || requests == NULL || count == 0U ||
        count > CANOPEN_MASTER_PDO_QUEUE_CAPACITY ||
        !service->snapshot.initialized || !service->snapshot.can_normal ||
        service->can_index >= CANOPEN_MASTER_BUS_COUNT ||
        !pdo_group_descriptor_is_valid(descriptor, count)) {
        return false;
    }

    for (uint8_t i = 0U; i < count; ++i) {
        if (!pdo_request_is_valid(&requests[i]) ||
            requests[i].group_sequence != requests[0].group_sequence) {
            return false;
        }
    }

    taskENTER_CRITICAL();
    if (!can_accept_pdo_group(service, requests[0].group_sequence)) {
        service->snapshot.pdo_dropped_count++;
        service->snapshot.pdo_group_conflict_drop_count++;
        service->snapshot.last_pdo_failed_reason =
            (uint8_t)CANOPEN_MASTER_PDO_FAIL_GROUP_CONFLICT;
        taskEXIT_CRITICAL();
        return false;
    }
    if ((uint8_t)(CANOPEN_MASTER_PDO_QUEUE_CAPACITY - service->pdo_queue_count) < count) {
        service->snapshot.pdo_dropped_count++;
        service->snapshot.pdo_queue_full_drop_count++;
        service->snapshot.last_pdo_failed_reason =
            (uint8_t)CANOPEN_MASTER_PDO_FAIL_QUEUE_FULL;
        taskEXIT_CRITICAL();
        return false;
    }
    if (!pdo_group_is_active(service)) {
        begin_pdo_group(service, requests[0].group_sequence, count, descriptor);
    }

    for (uint8_t i = 0U; i < count; ++i) {
        service->pdo_queue[service->pdo_queue_head] = requests[i];
        service->pdo_queue_head =
            (uint8_t)((service->pdo_queue_head + 1U) % CANOPEN_MASTER_PDO_QUEUE_CAPACITY);
        service->pdo_queue_count++;
    }
    service->snapshot.pdo_queued_count = service->pdo_queue_count;
    taskEXIT_CRITICAL();
    return true;
}

bool canopen_master_service_queue_pdo_batch(canopen_master_service_t *service,
                                            const canopen_master_pdo_request_t *requests,
                                            uint8_t count)
{
    return canopen_master_service_queue_pdo_batch_with_descriptor(
        service,
        requests,
        count,
        NULL);
}

uint8_t canopen_master_service_pdo_queue_available(const canopen_master_service_t *service)
{
    uint8_t available = 0U;

    if (service == NULL) {
        return 0U;
    }

    taskENTER_CRITICAL();
    if (service->pdo_queue_count < CANOPEN_MASTER_PDO_QUEUE_CAPACITY) {
        available = (uint8_t)(CANOPEN_MASTER_PDO_QUEUE_CAPACITY - service->pdo_queue_count);
    }
    taskEXIT_CRITICAL();
    return available;
}

bool canopen_master_service_realtime_pdo_idle(
    const canopen_master_service_t *service)
{
    if (service == NULL) {
        return false;
    }
    return service->pdo_queue_count == 0U &&
           !service->pdo_in_flight &&
           service->active_pdo_group_state !=
               CANOPEN_MASTER_PDO_GROUP_STATE_QUEUED &&
           service->active_pdo_group_state !=
               CANOPEN_MASTER_PDO_GROUP_STATE_ARM_IN_FLIGHT &&
           service->active_pdo_group_state !=
               CANOPEN_MASTER_PDO_GROUP_STATE_TRIGGER_IN_FLIGHT;
}

bool canopen_master_service_sdo_download_idle(
    const canopen_master_service_t *service)
{
    if (service == NULL) {
        return false;
    }
    return service->command_queue_count == 0U &&
           !service->sdo_download_active;
}

bool canopen_master_service_pdo_group_pending(const canopen_master_service_t *service,
                                              uint32_t group_sequence)
{
    if (service == NULL || group_sequence == 0U) {
        return false;
    }

    taskENTER_CRITICAL();
    if (service->active_pdo_group_sequence == group_sequence &&
        pdo_group_is_active(service)) {
        taskEXIT_CRITICAL();
        return true;
    }
    if (service->pdo_in_flight &&
        service->pdo_in_flight_request.group_sequence == group_sequence) {
        taskEXIT_CRITICAL();
        return true;
    }
    for (uint8_t i = 0U; i < service->pdo_queue_count; ++i) {
        uint8_t slot =
            (uint8_t)((service->pdo_queue_tail + i) % CANOPEN_MASTER_PDO_QUEUE_CAPACITY);
        if (service->pdo_queue[slot].group_sequence == group_sequence) {
            taskEXIT_CRITICAL();
            return true;
        }
    }
    taskEXIT_CRITICAL();
    return false;
}

bool canopen_master_service_pdo_group_failed(const canopen_master_service_t *service,
                                             uint32_t group_sequence)
{
    if (service == NULL || group_sequence == 0U) {
        return false;
    }
    if (service->snapshot.last_pdo_failed_group_sequence == group_sequence) {
        return true;
    }
    for (uint8_t i = 0U;
         i < CANOPEN_MASTER_PDO_RESULT_HISTORY_CAPACITY;
         ++i) {
        if (service->pdo_result_history_sequence[i] == group_sequence &&
            service->pdo_result_history_state[i] ==
                (uint8_t)CANOPEN_MASTER_PDO_GROUP_STATE_FAILED) {
            return true;
        }
    }
    return false;
}

bool canopen_master_service_pdo_group_cancelled(const canopen_master_service_t *service,
                                                uint32_t group_sequence)
{
    if (service == NULL || group_sequence == 0U) {
        return false;
    }
    if (service->active_pdo_group_sequence == group_sequence &&
        service->active_pdo_group_state ==
            CANOPEN_MASTER_PDO_GROUP_STATE_CANCELLED) {
        return true;
    }
    for (uint8_t i = 0U;
         i < CANOPEN_MASTER_PDO_RESULT_HISTORY_CAPACITY;
         ++i) {
        if (service->pdo_result_history_sequence[i] == group_sequence &&
            service->pdo_result_history_state[i] ==
                (uint8_t)CANOPEN_MASTER_PDO_GROUP_STATE_CANCELLED) {
            return true;
        }
    }
    return false;
}

canopen_master_pdo_group_result_t canopen_master_service_pdo_group_result(
    const canopen_master_service_t *service,
    uint32_t group_sequence)
{
    if (service == NULL || group_sequence == 0U) {
        return CANOPEN_MASTER_PDO_GROUP_RESULT_UNKNOWN;
    }
    if (canopen_master_service_pdo_group_pending(service, group_sequence)) {
        return CANOPEN_MASTER_PDO_GROUP_RESULT_PENDING;
    }
    if (canopen_master_service_pdo_group_failed(service, group_sequence)) {
        return CANOPEN_MASTER_PDO_GROUP_RESULT_FAILED;
    }
    if (canopen_master_service_pdo_group_cancelled(service, group_sequence)) {
        return CANOPEN_MASTER_PDO_GROUP_RESULT_CANCELLED;
    }
    if (service->active_pdo_group_sequence == group_sequence &&
        service->active_pdo_group_state ==
            CANOPEN_MASTER_PDO_GROUP_STATE_COMPLETE) {
        return CANOPEN_MASTER_PDO_GROUP_RESULT_COMPLETE;
    }
    for (uint8_t i = 0U;
         i < CANOPEN_MASTER_PDO_RESULT_HISTORY_CAPACITY;
         ++i) {
        if (service->pdo_result_history_sequence[i] != group_sequence) {
            continue;
        }
        switch ((canopen_master_pdo_group_state_t)
                    service->pdo_result_history_state[i]) {
        case CANOPEN_MASTER_PDO_GROUP_STATE_COMPLETE:
            return CANOPEN_MASTER_PDO_GROUP_RESULT_COMPLETE;
        case CANOPEN_MASTER_PDO_GROUP_STATE_FAILED:
            return CANOPEN_MASTER_PDO_GROUP_RESULT_FAILED;
        case CANOPEN_MASTER_PDO_GROUP_STATE_CANCELLED:
            return CANOPEN_MASTER_PDO_GROUP_RESULT_CANCELLED;
        default:
            break;
        }
    }
    return CANOPEN_MASTER_PDO_GROUP_RESULT_UNKNOWN;
}

bool canopen_master_service_cancel_pdo_group(canopen_master_service_t *service,
                                             uint32_t group_sequence)
{
    if (service == NULL || group_sequence == 0U) {
        return false;
    }

    taskENTER_CRITICAL();
    if (service->active_pdo_group_sequence == group_sequence) {
        bool trigger_in_flight = service->pdo_in_flight &&
            service->pdo_in_flight_request.group_sequence == group_sequence &&
            pdo_phase_is_trigger(service->pdo_in_flight_request.phase);
        service->active_pdo_cancel_requested = true;
        service->active_pdo_cancel_after_inflight =
            service->pdo_in_flight &&
            service->pdo_in_flight_request.group_sequence == group_sequence;
        service->active_pdo_trigger_started =
            service->active_pdo_trigger_complete_frames > 0U || trigger_in_flight;
        service->active_pdo_trigger_complete_frames_at_cancel =
            service->active_pdo_trigger_complete_frames;
    }
    cancel_queued_pdo_group(service, group_sequence);
    if (service->active_pdo_group_sequence == group_sequence &&
        !service->pdo_in_flight) {
        service->active_pdo_group_state = CANOPEN_MASTER_PDO_GROUP_STATE_CANCELLED;
        service->active_pdo_in_flight_frames = 0U;
        sync_pdo_group_snapshot(service);
    }
    taskEXIT_CRITICAL();
    return true;
}

void canopen_master_service_inhibit_downloads(canopen_master_service_t *service,
                                              bool inhibit)
{
    if (service == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    service->downloads_inhibited = inhibit;
    if (inhibit) {
        service->snapshot.dropped_command_count += service->command_queue_count;
        service->command_queue_count = 0U;
        service->command_queue_head = 0U;
        service->command_queue_tail = 0U;
    }
    taskEXIT_CRITICAL();
}

void canopen_master_service_cancel_realtime_pdo(canopen_master_service_t *service)
{
    if (service == NULL) {
        return;
    }

    taskENTER_CRITICAL();
    if (pdo_group_is_active(service)) {
        record_pdo_group_result(service,
                                service->active_pdo_group_sequence,
                                CANOPEN_MASTER_PDO_GROUP_STATE_CANCELLED);
    }
    service->pdo_queue_head = 0U;
    service->pdo_queue_tail = 0U;
    service->pdo_queue_count = 0U;
    service->snapshot.pdo_queued_count = 0U;

    service->pdo_in_flight = false;
    service->pdo_in_flight_submit_ms = 0U;
    service->pdo_in_flight_tx_complete_baseline = 0U;
    service->sync_in_flight = false;
    service->sync_in_flight_submit_ms = 0U;
    service->sync_in_flight_tx_complete_baseline = 0U;
    service->primary_tx_busy_since_ms = 0U;
    service->active_pdo_cancel_requested = false;
    service->active_pdo_cancel_after_inflight = false;
    service->active_pdo_trigger_started = false;
    service->active_pdo_trigger_complete_frames_at_cancel = 0U;
    service->active_pdo_group_sequence = 0U;
    service->active_pdo_group_state = CANOPEN_MASTER_PDO_GROUP_STATE_IDLE;
    service->active_pdo_expected_frames = 0U;
    service->active_pdo_tx_complete_frames = 0U;
    service->active_pdo_failed_frames = 0U;
    service->active_pdo_in_flight_frames = 0U;
    service->active_pdo_arm_complete_frames = 0U;
    service->active_pdo_trigger_complete_frames = 0U;
    sync_pdo_group_snapshot(service);
    taskEXIT_CRITICAL();
}

bool canopen_master_service_recover_transport(canopen_master_service_t *service)
{
    if (service == NULL || service->can_index >= CANOPEN_MASTER_BUS_COUNT) {
        return false;
    }

    CAN_Type *can = s_can_info[service->can_index].can_base;
    hpm_can_data_t *data = &hpm_canopen_data[service->can_index];
    hpm_stat_t status;

    /* The CAN task owns this service, but its RX/TX ISR may otherwise run
     * while the controller registers are being rebuilt.  Preserve the SDK
     * adapter's current filter list/configuration; can_init() restores those
     * hardware filters after can_deinit() clears the stuck primary TX lane.
     */
    intc_m_disable_irq(s_can_info[service->can_index].irq_num);
    can_deinit(can);
    status = can_init(can,
                      &data->config,
                      board_init_can_clock(can));
    data->has_sent_out = false;

    taskENTER_CRITICAL();
    s_canopen_pdo_tx_complete_count[service->can_index] = 0U;
    service->observed_pdo_tx_complete_count = 0U;
    service->pdo_in_flight = false;
    service->pdo_in_flight_submit_ms = 0U;
    service->pdo_in_flight_tx_complete_baseline = 0U;
    service->sync_in_flight = false;
    service->sync_in_flight_submit_ms = 0U;
    service->sync_in_flight_tx_complete_baseline = 0U;
    service->primary_tx_busy_since_ms = 0U;
    service->snapshot.sync_in_flight = false;
    taskEXIT_CRITICAL();

    intc_m_enable_irq_with_priority(s_can_info[service->can_index].irq_num,
                                    s_can_info[service->can_index].priority);

    service->snapshot.last_transport_recovery_ms = service->callback_now_ms;
    service->next_transport_recovery_ms =
        service->callback_now_ms + ECU_CANOPEN_TRANSPORT_RECOVERY_BACKOFF_MS;
    if (status != status_success) {
        service->snapshot.can_normal = false;
        service->snapshot.transport_recovery_failure_count++;
        note_error(service, -EIO);
        return false;
    }

    service->snapshot.can_normal = true;
    service->snapshot.state = CANOPEN_MASTER_STATE_RUNNING;
    service->snapshot.transport_recovery_count++;
    service->snapshot.last_pdo_current_error = 0;
    service->snapshot.last_error = 0;
    service->bus_off_active = false;
    return true;
}

void canopen_master_service_note_pdo_safety_inhibit(canopen_master_service_t *service)
{
    if (service == NULL) {
        return;
    }
    service->snapshot.pdo_safety_inhibit_count++;
    service->snapshot.last_pdo_failed_reason =
        (uint8_t)CANOPEN_MASTER_PDO_FAIL_SAFETY_INHIBITED;
}

void canopen_master_service_note_pdo_same_target_coalesced(canopen_master_service_t *service)
{
    if (service != NULL) {
        service->snapshot.pdo_same_target_coalesce_count++;
    }
}

bool canopen_master_service_has_node_evidence(const canopen_master_service_t *service,
                                              uint8_t node_id)
{
    if (service == NULL || node_id == 0U) {
        return false;
    }

    return (service->snapshot.last_heartbeat_state != 0U &&
            service->snapshot.last_sdo_node_id == node_id) ||
           (service->snapshot.sdo_upload_count > 0U &&
            service->snapshot.last_sdo_node_id == node_id &&
            service->snapshot.last_sdo_abort_code == 0U);
}

bool canopen_master_service_diagnostic_scan_allowed(const canopen_master_service_t *service,
                                                    uint32_t now_ms)
{
    if (service == NULL || !service->periodic_sdo_enabled ||
        service->pdo_in_flight || service->pdo_queue_count > 0U ||
        pdo_group_is_active(service)) {
        return false;
    }
    return now_ms >= service->sdo_next_retry_ms;
}

void canopen_master_service_set_periodic_sdo_enabled(canopen_master_service_t *service,
                                                     bool enabled)
{
    if (service != NULL) {
        service->periodic_sdo_enabled = enabled;
    }
}

static void drop_current_pdo_queue_item(canopen_master_service_t *service)
{
    if (service == NULL || service->pdo_queue_count == 0U) {
        return;
    }
    service->pdo_queue_tail =
        (uint8_t)((service->pdo_queue_tail + 1U) % CANOPEN_MASTER_PDO_QUEUE_CAPACITY);
    service->pdo_queue_count--;
    service->snapshot.pdo_queued_count = service->pdo_queue_count;
}

static void note_pdo_failure(canopen_master_service_t *service,
                             const canopen_master_pdo_request_t *request,
                             int error,
                             canopen_master_pdo_fail_reason_t reason,
                             uint32_t now_ms)
{
    service->snapshot.pdo_tx_error_count++;
    service->snapshot.command_error_count++;
    service->snapshot.last_pdo_failed_group_sequence = request->group_sequence;
    service->snapshot.last_pdo_failed_group_id = request->group_sequence;
    service->snapshot.last_pdo_failed_cob_id = request->cob_id;
    service->snapshot.last_pdo_failed_node_id = request->node_id;
    service->snapshot.last_pdo_failed_phase = (uint8_t)request->phase;
    service->snapshot.last_pdo_current_error = error;
    service->snapshot.last_pdo_error = error;
    service->snapshot.last_pdo_failed_error = error;
    service->snapshot.last_pdo_failed_ms = now_ms;
    service->snapshot.last_pdo_failed_reason = (uint8_t)reason;
    service->snapshot.last_error = error;
}

static bool pdo_tail_matches(const canopen_master_service_t *service,
                             const canopen_master_pdo_request_t *request)
{
    if (service == NULL || request == NULL || service->pdo_queue_count == 0U) {
        return false;
    }

    const canopen_master_pdo_request_t *tail =
        &service->pdo_queue[service->pdo_queue_tail];
    return tail->group_sequence == request->group_sequence &&
           tail->cob_id == request->cob_id &&
           tail->phase == request->phase &&
           tail->node_id == request->node_id;
}

static void cancel_queued_pdo_group(canopen_master_service_t *service,
                                    uint32_t group_sequence)
{
    if (service == NULL || group_sequence == 0U || service->pdo_queue_count == 0U) {
        return;
    }

    uint8_t old_tail = service->pdo_queue_tail;
    uint8_t old_count = service->pdo_queue_count;
    uint8_t write = old_tail;
    uint8_t kept = 0U;
    bool preserved_in_flight_tail = false;

    for (uint8_t i = 0U; i < old_count; ++i) {
        uint8_t read = (uint8_t)((old_tail + i) % CANOPEN_MASTER_PDO_QUEUE_CAPACITY);
        if (service->pdo_queue[read].group_sequence == group_sequence) {
            if (!preserved_in_flight_tail &&
                service->pdo_in_flight &&
                pdo_tail_matches(service, &service->pdo_in_flight_request) &&
                read == old_tail) {
                preserved_in_flight_tail = true;
            } else {
                service->snapshot.pdo_dropped_count++;
                continue;
            }
        }

        if (service->pdo_queue[read].group_sequence == group_sequence &&
            preserved_in_flight_tail &&
            read != old_tail) {
            service->snapshot.pdo_dropped_count++;
            continue;
        }

        if (write != read) {
            service->pdo_queue[write] = service->pdo_queue[read];
        }
        write = (uint8_t)((write + 1U) % CANOPEN_MASTER_PDO_QUEUE_CAPACITY);
        kept++;
    }

    service->pdo_queue_tail = old_tail;
    service->pdo_queue_head = write;
    service->pdo_queue_count = kept;
    service->snapshot.pdo_queued_count = kept;
}

static void fail_active_pdo_group(canopen_master_service_t *service,
                                  const canopen_master_pdo_request_t *request,
                                  int error,
                                  uint32_t now_ms)
{
    uint32_t group_sequence;

    if (service == NULL) {
        return;
    }

    group_sequence = request != NULL ?
                     request->group_sequence :
                     service->active_pdo_group_sequence;
    if (group_sequence == 0U) {
        return;
    }

    if (request != NULL) {
        canopen_master_pdo_fail_reason_t reason =
            error == -ETIMEDOUT ? CANOPEN_MASTER_PDO_FAIL_TX_TIMEOUT :
            CANOPEN_MASTER_PDO_FAIL_SUBMIT_ERROR;
        service->active_pdo_trigger_started =
            service->active_pdo_trigger_started ||
            service->active_pdo_trigger_complete_frames > 0U ||
            pdo_phase_is_trigger(request->phase);
        note_pdo_failure(service, request, error, reason, now_ms);
    }

    taskENTER_CRITICAL();
    service->pdo_in_flight = false;
    service->pdo_in_flight_tx_complete_baseline = 0U;
    cancel_queued_pdo_group(service, group_sequence);
    taskEXIT_CRITICAL();

    service->pdo_in_flight = false;
    service->active_pdo_group_sequence = group_sequence;
    service->active_pdo_group_state = CANOPEN_MASTER_PDO_GROUP_STATE_FAILED;
    service->active_pdo_failed_frames++;
    service->active_pdo_in_flight_frames = 0U;
    if (error == -ETIMEDOUT) {
        service->snapshot.last_pdo_tx_timeout_ms = now_ms;
    }
    sync_pdo_group_snapshot(service);
}

static void fail_active_pdo_group_without_request(
    canopen_master_service_t *service,
    int error,
    canopen_master_pdo_fail_reason_t reason,
    uint32_t now_ms)
{
    uint32_t group_sequence;

    if (service == NULL || service->active_pdo_group_sequence == 0U) {
        return;
    }

    group_sequence = service->active_pdo_group_sequence;
    taskENTER_CRITICAL();
    cancel_queued_pdo_group(service, group_sequence);
    taskEXIT_CRITICAL();

    service->pdo_in_flight = false;
    service->pdo_in_flight_tx_complete_baseline = 0U;
    service->sync_in_flight = false;
    service->sync_in_flight_tx_complete_baseline = 0U;
    service->snapshot.sync_in_flight = false;
    service->active_pdo_group_sequence = group_sequence;
    service->active_pdo_group_state = CANOPEN_MASTER_PDO_GROUP_STATE_FAILED;
    service->active_pdo_failed_frames++;
    service->active_pdo_in_flight_frames = 0U;
    service->snapshot.pdo_tx_error_count++;
    service->snapshot.command_error_count++;
    service->snapshot.last_pdo_failed_group_sequence = group_sequence;
    service->snapshot.last_pdo_failed_group_id = group_sequence;
    service->snapshot.last_pdo_failed_cob_id = CANOPEN_MASTER_SYNC_COB_ID;
    service->snapshot.last_pdo_failed_node_id = 0U;
    service->snapshot.last_pdo_failed_phase = (uint8_t)CANOPEN_MASTER_PDO_PHASE_NONE;
    service->snapshot.last_pdo_current_error = error;
    service->snapshot.last_pdo_error = error;
    service->snapshot.last_pdo_failed_error = error;
    service->snapshot.last_pdo_failed_ms = now_ms;
    service->snapshot.last_pdo_failed_reason = (uint8_t)reason;
    service->snapshot.last_error = error;
    if (error == -ETIMEDOUT) {
        service->snapshot.last_pdo_tx_timeout_ms = now_ms;
    }
    sync_pdo_group_snapshot(service);
}

static bool pdo_group_all_frames_completed(const canopen_master_service_t *service)
{
    return service != NULL &&
           service->active_pdo_group_sequence != 0U &&
           service->active_pdo_failed_frames == 0U &&
           service->active_pdo_tx_complete_frames >= service->active_pdo_expected_frames &&
           service->active_pdo_in_flight_frames == 0U &&
           !service->pdo_in_flight;
}

static bool pdo_group_ready_for_arm_sync(const canopen_master_service_t *service)
{
    return pdo_group_is_active(service) &&
           service->active_pdo_group_descriptor.sync_after_arm &&
           !service->active_pdo_arm_sync_sent &&
           service->active_pdo_arm_complete_frames >=
               service->active_pdo_group_descriptor.arm_frame_count &&
           service->active_pdo_in_flight_frames == 0U &&
           !service->pdo_in_flight &&
           !service->sync_in_flight;
}

static bool pdo_group_ready_for_trigger_sync(const canopen_master_service_t *service)
{
    return pdo_group_is_active(service) &&
           service->active_pdo_group_descriptor.sync_after_trigger &&
           !service->active_pdo_trigger_sync_sent &&
           pdo_group_all_frames_completed(service) &&
           !service->sync_in_flight;
}

static bool pdo_group_completion_syncs_done(const canopen_master_service_t *service)
{
    if (service == NULL || service->sync_in_flight) {
        return false;
    }
    if (service->active_pdo_group_descriptor.sync_after_trigger &&
        !service->active_pdo_trigger_sync_sent) {
        return false;
    }
    if (!service->active_pdo_group_descriptor.sync_after_trigger &&
        service->active_pdo_group_descriptor.sync_after_arm &&
        !service->active_pdo_arm_sync_sent) {
        return false;
    }
    return true;
}

static void finalize_completed_pdo_group_if_ready(canopen_master_service_t *service)
{
    if (pdo_group_is_active(service) &&
        pdo_group_all_frames_completed(service) &&
        pdo_group_completion_syncs_done(service)) {
        service->active_pdo_group_state = CANOPEN_MASTER_PDO_GROUP_STATE_COMPLETE;
        sync_pdo_group_snapshot(service);
    }
}

static void harvest_polled_primary_tx_complete(canopen_master_service_t *service);

static bool send_sync_frame(canopen_master_service_t *service,
                            uint32_t now_ms,
                            bool track_tx_completion)
{
    if (service == NULL || !service->snapshot.initialized ||
        !service->snapshot.can_normal ||
        service->can_index >= CANOPEN_MASTER_BUS_COUNT ||
        service->pdo_in_flight ||
        (track_tx_completion && service->sync_in_flight)) {
        return false;
    }

    struct can_frame frame;
    memset(&frame, 0, sizeof(frame));
    frame.id = CANOPEN_MASTER_SYNC_COB_ID;
    frame.dlc = 0U;

    /* The HPM primary TX buffer exposes completion through a sticky event flag.
     * Reap it immediately before every submission as well as in the periodic
     * queue pump.  This keeps untracked SYNC frames from leaving the primary
     * buffer looking busy to the next realtime PDO group.
     */
    harvest_polled_primary_tx_complete(service);

    uint32_t tx_complete_baseline =
        s_canopen_pdo_tx_complete_count[service->can_index];
    int result = hpm_can_send((struct device *)&hpm_canopen_dev[service->can_index],
                              &frame);
    if (result == 0) {
        if (track_tx_completion) {
            service->sync_in_flight = true;
            service->sync_in_flight_submit_ms = now_ms;
            service->sync_in_flight_tx_complete_baseline =
                tx_complete_baseline;
            service->snapshot.sync_in_flight = true;
            service->snapshot.sync_in_flight_submit_ms = now_ms;
        }
        service->snapshot.sync_tx_count++;
        service->snapshot.last_sync_tx_ms = now_ms;
        service->snapshot.last_sync_error = 0;
        return true;
    }

    service->snapshot.last_sync_error = result;
    if (result == -EBUSY) {
        service->snapshot.pdo_tx_busy_defer_count++;
    } else {
        service->snapshot.sync_tx_error_count++;
        service->snapshot.last_error = result;
    }
    return false;
}

static bool start_required_pdo_group_sync(canopen_master_service_t *service,
                                          uint32_t now_ms)
{
    if (pdo_group_ready_for_arm_sync(service)) {
        /* Realtime RPDO groups must preserve the order:
         * arm PDOs -> SYNC -> trigger PDOs -> SYNC.  The actuator PDO frames
         * and both ordering SYNC edges are removed only after the designated
         * primary-buffer TX-complete event.  A missing event is bounded by the
         * same timeout/recovery path as an actuator PDO; otherwise one stuck
         * SYNC can leave the bus permanently busy while software incorrectly
         * declares the group complete.
         */
        if (send_sync_frame(service, now_ms, true)) {
            service->active_pdo_arm_sync_sent = true;
            return true;
        }
        if (service->snapshot.last_sync_error != -EBUSY) {
            fail_active_pdo_group_without_request(service,
                                                  service->snapshot.last_sync_error,
                                                  CANOPEN_MASTER_PDO_FAIL_SUBMIT_ERROR,
                                                  now_ms);
        }
        return false;
    }

    if (pdo_group_ready_for_trigger_sync(service)) {
        if (send_sync_frame(service, now_ms, true)) {
            service->active_pdo_trigger_sync_sent = true;
            return true;
        }
        if (service->snapshot.last_sync_error != -EBUSY) {
            fail_active_pdo_group_without_request(service,
                                                  service->snapshot.last_sync_error,
                                                  CANOPEN_MASTER_PDO_FAIL_SUBMIT_ERROR,
                                                  now_ms);
        }
        return false;
    }

    return false;
}

static void complete_in_flight_pdo(canopen_master_service_t *service,
                                   uint32_t now_ms)
{
    bool tail_ok = false;
    canopen_master_pdo_request_t request;

    if (service == NULL || !service->pdo_in_flight) {
        return;
    }

    request = service->pdo_in_flight_request;

    taskENTER_CRITICAL();
    tail_ok = pdo_tail_matches(service, &request);
    if (tail_ok) {
        drop_current_pdo_queue_item(service);
    }
    taskEXIT_CRITICAL();

    if (!tail_ok) {
        fail_active_pdo_group(service, &request, -EIO, now_ms);
        return;
    }

    service->pdo_in_flight = false;
    service->pdo_in_flight_tx_complete_baseline = 0U;
    service->active_pdo_in_flight_frames = 0U;
    service->active_pdo_tx_complete_frames++;
    if (pdo_phase_is_arm(request.phase)) {
        service->active_pdo_arm_complete_frames++;
    } else if (pdo_phase_is_trigger(request.phase)) {
        service->active_pdo_trigger_complete_frames++;
        service->active_pdo_trigger_started = true;
    }

    service->snapshot.pdo_tx_count++;
    service->snapshot.last_pdo_tx_complete_ms = now_ms;
    service->snapshot.last_pdo_tx_group_sequence = request.group_sequence;
    service->snapshot.last_pdo_tx_cob_id = request.cob_id;
    service->snapshot.last_pdo_tx_node_id = request.node_id;
    service->snapshot.last_pdo_tx_phase = (uint8_t)request.phase;
    service->snapshot.last_pdo_current_error = 0;
    service->snapshot.last_pdo_error = 0;
    service->snapshot.last_error = 0;

    if (service->active_pdo_group_sequence == request.group_sequence &&
        service->active_pdo_cancel_requested) {
        bool trigger_was_started =
            service->active_pdo_trigger_started ||
            service->active_pdo_trigger_complete_frames_at_cancel > 0U;
        service->active_pdo_cancel_after_inflight = false;
        if (trigger_was_started) {
            note_pdo_failure(service,
                             &request,
                             -1,
                             CANOPEN_MASTER_PDO_FAIL_GROUP_CANCELLED,
                             now_ms);
            service->active_pdo_failed_frames++;
            service->active_pdo_group_state =
                CANOPEN_MASTER_PDO_GROUP_STATE_FAILED;
        } else {
            service->active_pdo_group_state =
                CANOPEN_MASTER_PDO_GROUP_STATE_CANCELLED;
        }
        sync_pdo_group_snapshot(service);
        return;
    }

    sync_pdo_group_snapshot(service);
    finalize_completed_pdo_group_if_ready(service);
}

static void complete_in_flight_sync(canopen_master_service_t *service,
                                    uint32_t now_ms)
{
    if (service == NULL || !service->sync_in_flight) {
        return;
    }

    service->sync_in_flight = false;
    service->sync_in_flight_submit_ms = 0U;
    service->sync_in_flight_tx_complete_baseline = 0U;
    service->snapshot.sync_in_flight = false;
    service->snapshot.sync_tx_complete_count++;
    service->snapshot.last_sync_tx_complete_ms = now_ms;
    service->snapshot.last_sync_error = 0;
}

static void harvest_polled_primary_tx_complete(canopen_master_service_t *service)
{
    if (service == NULL || service->can_index >= CANOPEN_MASTER_BUS_COUNT) {
        return;
    }

    CAN_Type *can = s_can_info[service->can_index].can_base;
    uint8_t tx_rx_flags = can_get_tx_rx_flags(can);
    if ((tx_rx_flags & CAN_EVENT_TX_PRIMARY_BUF) != 0U) {
        can_clear_tx_rx_flags(can, CAN_EVENT_TX_PRIMARY_BUF);
        s_canopen_pdo_tx_complete_count[service->can_index]++;
    }
}

static void process_pdo_tx_complete_events(canopen_master_service_t *service,
                                           uint32_t now_ms)
{
    if (service == NULL || service->can_index >= CANOPEN_MASTER_BUS_COUNT) {
        return;
    }

    harvest_polled_primary_tx_complete(service);

    /* TX interrupt flags are controller-wide: background NMT/SDO and untracked
     * feedback/group SYNC frames use the same primary-buffer event as realtime
     * PDO.  Never infer ownership from the raw event count.  The TPE bit is the
     * hardware source of truth for the currently serialized primary-buffer
     * transaction; it clears only after that frame leaves the controller.
     */
    uint32_t complete_count =
        s_canopen_pdo_tx_complete_count[service->can_index];
    service->observed_pdo_tx_complete_count = complete_count;
    if (primary_tx_idle(service)) {
        if (service->sync_in_flight &&
            complete_count != service->sync_in_flight_tx_complete_baseline) {
            complete_in_flight_sync(service, now_ms);
        } else if (service->pdo_in_flight &&
                   complete_count !=
                       service->pdo_in_flight_tx_complete_baseline) {
            complete_in_flight_pdo(service, now_ms);
        }
    }
}

static bool sync_in_flight_timed_out(const canopen_master_service_t *service,
                                     uint32_t now_ms)
{
    return service != NULL &&
           service->sync_in_flight &&
           (now_ms - service->sync_in_flight_submit_ms) >=
               CANOPEN_MASTER_PDO_TX_TIMEOUT_MS;
}

static bool pdo_in_flight_timed_out(const canopen_master_service_t *service,
                                    uint32_t now_ms)
{
    return service != NULL &&
           service->pdo_in_flight &&
           (now_ms - service->pdo_in_flight_submit_ms) >=
               CANOPEN_MASTER_PDO_TX_TIMEOUT_MS;
}

static bool start_next_pdo_frame(canopen_master_service_t *service,
                                 uint32_t now_ms)
{
    canopen_master_pdo_request_t request;

    if (service == NULL || service->pdo_in_flight || service->sync_in_flight) {
        return false;
    }

    taskENTER_CRITICAL();
    if (service->pdo_queue_count == 0U) {
        taskEXIT_CRITICAL();
        return false;
    }
    request = service->pdo_queue[service->pdo_queue_tail];
    taskEXIT_CRITICAL();

    if (request.last_attempt_ms == now_ms &&
        (request.retry_count != 0U ||
         service->snapshot.last_pdo_current_error == -EBUSY)) {
        return false;
    }

    if (!pdo_group_is_active(service)) {
        begin_pdo_group(service, request.group_sequence, 1U, NULL);
    }

    if (service->active_pdo_group_sequence != request.group_sequence) {
        return false;
    }

    if (pdo_phase_is_trigger(request.phase)) {
        uint8_t required_arms =
            service->active_pdo_group_descriptor.arm_frame_count != 0U ?
            service->active_pdo_group_descriptor.arm_frame_count : 1U;
        if (service->active_pdo_arm_complete_frames < required_arms) {
            fail_active_pdo_group(service, &request, -EIO, now_ms);
            return false;
        }
        if (service->active_pdo_group_descriptor.sync_after_arm &&
            (!service->active_pdo_arm_sync_sent || service->sync_in_flight)) {
            return false;
        }
    }

    struct can_frame frame;
    memset(&frame, 0, sizeof(frame));
    frame.id = request.cob_id;
    frame.dlc = request.size;
    memcpy(frame.data, request.data, request.size);

    harvest_polled_primary_tx_complete(service);

    uint32_t tx_complete_baseline =
        s_canopen_pdo_tx_complete_count[service->can_index];
    int result = hpm_can_send((struct device *)&hpm_canopen_dev[service->can_index],
                              &frame);
    if (result == 0) {
        service->pdo_in_flight_request = request;
        service->pdo_in_flight = true;
        service->pdo_in_flight_submit_ms = now_ms;
        service->pdo_in_flight_tx_complete_baseline =
            tx_complete_baseline;
        service->active_pdo_submitted_frames++;
        service->active_pdo_in_flight_frames = 1U;
        service->active_pdo_group_state =
            pdo_phase_is_trigger(request.phase) ?
            CANOPEN_MASTER_PDO_GROUP_STATE_TRIGGER_IN_FLIGHT :
            CANOPEN_MASTER_PDO_GROUP_STATE_ARM_IN_FLIGHT;
        if (pdo_phase_is_trigger(request.phase)) {
            service->active_pdo_trigger_started = true;
        }
        service->snapshot.last_pdo_current_error = 0;
        service->snapshot.last_pdo_error = 0;
        service->snapshot.last_error = 0;
        sync_pdo_group_snapshot(service);
        return true;
    }

    taskENTER_CRITICAL();
    if (pdo_tail_matches(service, &request)) {
        service->pdo_queue[service->pdo_queue_tail].last_attempt_ms = now_ms;
        if (result != -EBUSY) {
            service->pdo_queue[service->pdo_queue_tail].retry_count++;
        }
        request = service->pdo_queue[service->pdo_queue_tail];
    }
    taskEXIT_CRITICAL();

    if (result == -EBUSY) {
        service->snapshot.pdo_tx_busy_defer_count++;
        service->snapshot.last_pdo_current_error = result;
        return false;
    }

    if (request.retry_count >= CANOPEN_MASTER_PDO_TX_MAX_RETRIES) {
        fail_active_pdo_group(service, &request, result, now_ms);
    } else {
        service->snapshot.last_pdo_current_error = result;
        service->snapshot.last_pdo_error = result;
    }
    return false;
}

static void wait_briefly_for_pdo_tx_complete(canopen_master_service_t *service,
                                             uint32_t now_ms)
{
    for (uint32_t elapsed_us = 0U;
         service != NULL && service->pdo_in_flight &&
         elapsed_us < CANOPEN_MASTER_PDO_TX_COMPLETE_POLL_US;
         ++elapsed_us) {
        process_pdo_tx_complete_events(service, now_ms);
        if (!service->pdo_in_flight) {
            return;
        }
        board_delay_us(1U);
    }
}

static void process_pdo_tx_queue(canopen_master_service_t *service,
                                 uint32_t now_ms)
{
    process_pdo_tx_complete_events(service, now_ms);

    if (sync_in_flight_timed_out(service, now_ms)) {
        service->sync_in_flight = false;
        service->sync_in_flight_tx_complete_baseline = 0U;
        service->snapshot.sync_in_flight = false;
        service->snapshot.sync_tx_timeout_count++;
        service->snapshot.sync_tx_error_count++;
        service->snapshot.last_sync_error = -ETIMEDOUT;
        service->snapshot.last_error = -ETIMEDOUT;
        if (pdo_group_is_active(service)) {
            fail_active_pdo_group_without_request(service,
                                                  -ETIMEDOUT,
                                                  CANOPEN_MASTER_PDO_FAIL_TX_TIMEOUT,
                                                  now_ms);
            return;
        }
    }

    if (pdo_in_flight_timed_out(service, now_ms)) {
        fail_active_pdo_group(service,
                              &service->pdo_in_flight_request,
                              -ETIMEDOUT,
                              now_ms);
        return;
    }

    finalize_completed_pdo_group_if_ready(service);
    if (start_required_pdo_group_sync(service, now_ms)) {
        return;
    }
    if (service->sync_in_flight ||
        service->active_pdo_group_state == CANOPEN_MASTER_PDO_GROUP_STATE_FAILED) {
        return;
    }

    for (uint8_t sent = 0U; sent < CANOPEN_MASTER_PDO_TX_BURST_LIMIT; ++sent) {
        if (!start_next_pdo_frame(service, now_ms)) {
            if (start_required_pdo_group_sync(service, now_ms)) {
                return;
            }
            finalize_completed_pdo_group_if_ready(service);
            return;
        }

        wait_briefly_for_pdo_tx_complete(service, now_ms);
        if (service->pdo_in_flight ||
            service->sync_in_flight ||
            service->active_pdo_group_state == CANOPEN_MASTER_PDO_GROUP_STATE_FAILED ||
            service->active_pdo_group_state == CANOPEN_MASTER_PDO_GROUP_STATE_CANCELLED) {
            return;
        }
        if (start_required_pdo_group_sync(service, now_ms)) {
            return;
        }
        finalize_completed_pdo_group_if_ready(service);
    }
}

static bool start_sdo_upload(canopen_master_service_t *service,
                             uint8_t node_id,
                             uint16_t index,
                             uint8_t subindex)
{
    if (service == NULL || co == NULL || co->SDOclient == NULL) {
        note_error(service, -1);
        return false;
    }

    service->active_sdo_node_id = node_id;
    service->active_sdo_index = index;
    service->active_sdo_subindex = subindex;
    service->active_sdo_start_ms = service->callback_now_ms;
    if (node_id == ECU_CANOPEN_STEER_RR_NODE_ID) {
        service->active_sdo_boot_count = service->snapshot.node_feedback[node_id].bootup_count;
    }

    CO_SDO_return_t setup_result =
        CO_SDOclient_setup(&co->SDOclient[0],
                           CO_CAN_ID_SDO_CLI + node_id,
                           CO_CAN_ID_SDO_SRV + node_id,
                           node_id);
    if (setup_result != CO_SDO_RT_ok_communicationEnd) {
        note_error(service, (int32_t)setup_result);
        return false;
    }

    CO_SDO_return_t upload_result =
        CO_SDOclientUploadInitiate(&co->SDOclient[0],
                                   index,
                                   subindex,
                                   ECU_CANOPEN_SDO_TIMEOUT_MS,
                                   false);
    if (upload_result != CO_SDO_RT_ok_communicationEnd) {
        note_error(service, (int32_t)upload_result);
        return false;
    }

    service->sdo_active = true;
    return true;
}

static bool start_sdo_download(canopen_master_service_t *service,
                               const canopen_master_sdo_write_request_t *request)
{
    uint8_t payload[4] = {0};

    if (service == NULL || request == NULL || co == NULL ||
        co->SDOclient == NULL || !valid_sdo_size(request->size)) {
        return false;
    }

    CO_SDO_return_t setup_result =
        CO_SDOclient_setup(&co->SDOclient[0],
                           CO_CAN_ID_SDO_CLI + request->node_id,
                           CO_CAN_ID_SDO_SRV + request->node_id,
                           request->node_id);
    if (setup_result != CO_SDO_RT_ok_communicationEnd) {
        service->snapshot.command_error_count++;
        service->snapshot.last_error = (int32_t)setup_result;
        return false;
    }

    CO_SDO_return_t initiate_result =
        CO_SDOclientDownloadInitiate(&co->SDOclient[0],
                                     request->index,
                                     request->subindex,
                                     request->size,
                                     ECU_CANOPEN_SDO_TIMEOUT_MS,
                                     false);
    if (initiate_result != CO_SDO_RT_ok_communicationEnd) {
        service->snapshot.command_error_count++;
        service->snapshot.last_error = (int32_t)initiate_result;
        CO_SDOclientClose(&co->SDOclient[0]);
        return false;
    }

    write_le_value(payload, request->size, request->value);
    if (CO_SDOclientDownloadBufWrite(&co->SDOclient[0],
                                     payload,
                                     request->size) != request->size) {
        service->snapshot.command_error_count++;
        service->snapshot.last_error = -3;
        CO_SDOclientClose(&co->SDOclient[0]);
        return false;
    }

    service->active_download_index = request->index;
    service->active_download_subindex = request->subindex;
    service->active_download_size = request->size;
    service->active_download_value = request->value;
    service->active_download_request = *request;
    service->sdo_download_active = true;
    return true;
}

static void finish_sdo_download(canopen_master_service_t *service,
                                uint32_t elapsed_us)
{
    CO_SDO_abortCode_t abort_code = CO_SDO_AB_NONE;
    size_t transferred = 0U;

    if (service == NULL || co == NULL || co->SDOclient == NULL) {
        return;
    }

    CO_SDO_return_t result = CO_SDOclientDownload(&co->SDOclient[0],
                                                  elapsed_us,
                                                  false,
                                                  false,
                                                  &abort_code,
                                                  &transferred,
                                                  NULL);
    if (result > CO_SDO_RT_ok_communicationEnd) {
        return;
    }

    service->snapshot.last_download_index = service->active_download_index;
    service->snapshot.last_download_subindex = service->active_download_subindex;
    service->snapshot.last_download_size = service->active_download_size;
    service->snapshot.last_download_value = service->active_download_value;

    if (result < CO_SDO_RT_ok_communicationEnd) {
        service->snapshot.sdo_download_abort_count++;
        service->snapshot.last_download_abort_code = (uint32_t)abort_code;
        service->snapshot.command_error_count++;
        service->snapshot.last_error = (int32_t)result;
        if (service->sdo_offline_since_ms == 0U) {
            service->sdo_offline_since_ms = service->last_process_ms;
        }
        service->sdo_retry_backoff_ms =
            next_offline_backoff_ms(service->sdo_retry_backoff_ms);
        service->sdo_next_retry_ms =
            service->last_process_ms + service->sdo_retry_backoff_ms;
    } else {
        service->snapshot.sdo_download_count++;
        service->snapshot.last_download_abort_code = 0U;
        service->snapshot.last_error = 0;
        service->sdo_offline_since_ms = 0U;
        service->sdo_retry_backoff_ms = ECU_OFFLINE_BACKOFF_MIN_MS;
        service->sdo_next_retry_ms =
            service->last_process_ms + ECU_CANOPEN_SDO_PERIOD_MS;
    }

    (void)transferred;
    CO_SDOclientClose(&co->SDOclient[0]);
    service->sdo_download_active = false;
}

static void finish_sdo_upload(canopen_master_service_t *service,
                              uint32_t elapsed_us)
{
    CO_SDO_abortCode_t abort_code = CO_SDO_AB_NONE;
    CO_SDO_return_t result = CO_SDOclientUpload(&co->SDOclient[0],
                                                elapsed_us,
                                                false,
                                                &abort_code,
                                                NULL,
                                                NULL,
                                                NULL);
    if (result > CO_SDO_RT_ok_communicationEnd) {
        return;
    }

    if (result < CO_SDO_RT_ok_communicationEnd) {
        service->snapshot.last_sdo_node_id = service->active_sdo_node_id;
        service->snapshot.last_sdo_index = service->active_sdo_index;
        service->snapshot.last_sdo_subindex = service->active_sdo_subindex;
        service->snapshot.sdo_abort_count++;
        service->snapshot.last_sdo_abort_code = (uint32_t)abort_code;
        service->snapshot.last_error = (int32_t)result;
        if (service->sdo_offline_since_ms == 0U) {
            service->sdo_offline_since_ms = service->last_process_ms;
        }
        service->sdo_retry_backoff_ms =
            next_offline_backoff_ms(service->sdo_retry_backoff_ms);
        service->sdo_next_retry_ms =
            service->last_process_ms + service->sdo_retry_backoff_ms;
    } else {
        uint8_t data[8] = {0};
        size_t read_size = CO_SDOclientUploadBufRead(&co->SDOclient[0],
                                                     data,
                                                     sizeof(data));
        service->snapshot.last_sdo_node_id = service->active_sdo_node_id;
        service->snapshot.last_sdo_index = service->active_sdo_index;
        service->snapshot.last_sdo_subindex = service->active_sdo_subindex;
        service->snapshot.sdo_upload_count++;
        service->snapshot.last_sdo_size = (uint8_t)read_size;
        service->snapshot.last_sdo_value = read_le_u32(data, read_size);
        if (service->snapshot.bus == CANOPEN_MASTER_BUS_CAN2 &&
            service->active_sdo_node_id == ECU_CANOPEN_STEER_RR_NODE_ID &&
            service->active_sdo_index == ECU_CANOPEN_OBJ_STATUSWORD &&
            service->active_sdo_subindex == 0U && read_size == 2U) {
            /* Do not touch the ISR-owned TPDO snapshot. Age a response from
             * the start of the transaction, never its (possibly late) ACK. */
            taskENTER_CRITICAL();
            service->node8_statusword = (uint16_t)service->snapshot.last_sdo_value;
            service->node8_status_ms = service->active_sdo_start_ms;
            service->node8_status_boot_count = service->active_sdo_boot_count;
            service->node8_status_valid = true;
            taskEXIT_CRITICAL();
        }
        service->snapshot.last_sdo_abort_code = 0U;
        service->snapshot.last_error = 0;
        service->sdo_offline_since_ms = 0U;
        service->sdo_retry_backoff_ms = ECU_OFFLINE_BACKOFF_MIN_MS;
        service->sdo_next_retry_ms =
            service->last_process_ms + ECU_CANOPEN_SDO_PERIOD_MS;
    }

    CO_SDOclientClose(&co->SDOclient[0]);
    service->sdo_active = false;
}

static bool copy_debug_control(canopen_master_debug_control_t *out)
{
    const volatile canopen_master_debug_control_t *src =
        &g_canopen_master_debug_control;
    uint32_t sequence_before = src->command_sequence;

    if (out == NULL) {
        return false;
    }

    out->command_sequence = sequence_before;
    out->command = src->command;
    out->bus = src->bus;
    out->node_id = src->node_id;
    out->index = src->index;
    out->subindex = src->subindex;
    out->size = src->size;
    out->value = src->value;
    out->controlword = src->controlword;
    out->mode = src->mode;
    out->target_position = src->target_position;
    out->target_velocity = src->target_velocity;
    out->target_torque = src->target_torque;

    return sequence_before == src->command_sequence;
}

static void handle_debug_command(canopen_master_service_t *service)
{
    canopen_master_debug_control_t control;
    canopen_master_sdo_write_request_t request;
    CO_NMT_command_t nmt_command = CO_NMT_NO_COMMAND;

    if (service == NULL || co == NULL || !copy_debug_control(&control)) {
        return;
    }
    if (control.command_sequence == service->last_debug_sequence) {
        return;
    }
    if (control.bus != service->snapshot.bus) {
        return;
    }

    service->last_debug_sequence = control.command_sequence;
    service->snapshot.last_command_sequence = control.command_sequence;
    service->snapshot.last_command = control.command;
    service->snapshot.last_command_node_id =
        control.node_id != 0U ? control.node_id : service->snapshot.remote_node_id;

    if (control.command == CANOPEN_MASTER_DEBUG_COMMAND_NONE) {
        return;
    }

    if (debug_command_to_nmt(control.command, &nmt_command)) {
        (void)nmt_command;
        (void)canopen_master_service_request_nmt_locked(
            service,
            service->snapshot.last_command_node_id,
            control.command);
        return;
    }

    if (make_debug_sdo_request(service, &control, &request)) {
        (void)canopen_master_service_request_sdo_write(service,
                                                       request.node_id,
                                                       request.index,
                                                       request.subindex,
                                                       request.size,
                                                       request.value);
    } else {
        service->snapshot.command_error_count++;
        service->snapshot.last_error = -4;
    }
}

static bool bus_tpdo_node_range(canopen_master_bus_t bus,
                                uint8_t *first_node,
                                uint8_t *last_node,
                                uint8_t *required_mask)
{
    if (first_node == NULL || last_node == NULL || required_mask == NULL) {
        return false;
    }

    switch (bus) {
    case CANOPEN_MASTER_BUS_CAN2:
        *first_node = ECU_CANOPEN_DRIVE_FR_NODE_ID;
        *last_node = ECU_CANOPEN_STEER_RR_NODE_ID;
        *required_mask = 0xFFU;
        return true;
    case CANOPEN_MASTER_BUS_CAN3:
        *first_node = ECU_CANOPEN_LIFT_FR_NODE_ID;
        *last_node = ECU_CANOPEN_HYDRAULIC_PUMP_NODE_ID;
        *required_mask = 0x1FU;
        return true;
    default:
        return false;
    }
}

static bool bus_tpdo_node_from_cob_id(canopen_master_bus_t bus,
                                      uint16_t cob_id,
                                      bool *is_tpdo1,
                                      uint8_t *node_id)
{
    uint8_t first_node = 0U;
    uint8_t last_node = 0U;
    uint8_t required_mask = 0U;

    if (is_tpdo1 == NULL || node_id == NULL) {
        return false;
    }
    if (!bus_tpdo_node_range(bus, &first_node, &last_node, &required_mask)) {
        return false;
    }
    (void)required_mask;

    if (cob_id >= (uint16_t)(ECU_CANOPEN_TPDO1_BASE + first_node) &&
        cob_id <= (uint16_t)(ECU_CANOPEN_TPDO1_BASE + last_node)) {
        *is_tpdo1 = false;
        *node_id = (uint8_t)(cob_id - ECU_CANOPEN_TPDO1_BASE);
        return true;
    }

    if (cob_id >= (uint16_t)(ECU_CANOPEN_TPDO2_BASE + first_node) &&
        cob_id <= (uint16_t)(ECU_CANOPEN_TPDO2_BASE + last_node)) {
        *is_tpdo1 = true;
        *node_id = (uint8_t)(cob_id - ECU_CANOPEN_TPDO2_BASE);
        return true;
    }

    return false;
}

static void steer_tpdo_rx_callback(void *object, void *message)
{
    canopen_master_service_t *service = (canopen_master_service_t *)object;
    CO_CANrxMsg_t *rx_msg = (CO_CANrxMsg_t *)message;
    bool is_tpdo1 = false;
    uint8_t node_id = 0U;

    if (service == NULL || rx_msg == NULL) {
        return;
    }

    uint16_t cob_id = CO_CANrxMsg_readIdent(rx_msg);
    if (!bus_tpdo_node_from_cob_id(service->snapshot.bus,
                                   cob_id,
                                   &is_tpdo1,
                                   &node_id) ||
        node_id >= CANOPEN_MASTER_NODE_FEEDBACK_SLOTS) {
        service->snapshot.node_feedback[0].unexpected_tpdo_count++;
        return;
    }

    canopen_node_feedback_t *feedback = &service->snapshot.node_feedback[node_id];
    uint8_t dlc = CO_CANrxMsg_readDLC(rx_msg);
    uint8_t *data = CO_CANrxMsg_readData(rx_msg);
    if (dlc != 8U || data == NULL) {
        begin_feedback_write(feedback);
        feedback->malformed_tpdo_count++;
        end_feedback_write(feedback);
        return;
    }

    begin_feedback_write(feedback);
    if (!is_tpdo1) {
        feedback->actual_position_counts = canopen_read_le_i32(&data[0]);
        feedback->actual_velocity_units = canopen_read_le_i32(&data[4]);
        feedback->last_tpdo0_ms = canopen_isr_now_ms();
        feedback->tpdo0_rx_count++;
        feedback->tpdo0_valid = true;
    } else {
        feedback->fault_latched = canopen_read_le_u32_exact(&data[0]);
        feedback->statusword = canopen_read_le_u16(&data[4]);
        feedback->actual_current_raw = canopen_read_le_i16(&data[6]);
        feedback->last_tpdo1_ms = canopen_isr_now_ms();
        feedback->tpdo1_rx_count++;
        feedback->tpdo1_valid = true;
    }
    end_feedback_write(feedback);
}

static void heartbeat_rx_callback(void *object, void *message)
{
    canopen_master_service_t *service = (canopen_master_service_t *)object;
    CO_CANrxMsg_t *rx_msg = (CO_CANrxMsg_t *)message;
    uint8_t first_node = 0U;
    uint8_t last_node = 0U;
    uint8_t required_mask = 0U;

    if (service == NULL || rx_msg == NULL ||
        !bus_tpdo_node_range(service->snapshot.bus,
                             &first_node,
                             &last_node,
                             &required_mask)) {
        return;
    }
    (void)required_mask;

    uint16_t cob_id = CO_CANrxMsg_readIdent(rx_msg);
    uint8_t dlc = CO_CANrxMsg_readDLC(rx_msg);
    uint8_t *data = CO_CANrxMsg_readData(rx_msg);
    if (cob_id < (uint16_t)(CANOPEN_MASTER_HEARTBEAT_BASE + first_node) ||
        cob_id > (uint16_t)(CANOPEN_MASTER_HEARTBEAT_BASE + last_node) ||
        dlc != 1U || data == NULL) {
        return;
    }

    uint8_t node_id = (uint8_t)(cob_id - CANOPEN_MASTER_HEARTBEAT_BASE);
    if (node_id >= CANOPEN_MASTER_NODE_FEEDBACK_SLOTS) {
        return;
    }
    canopen_node_feedback_t *feedback = &service->snapshot.node_feedback[node_id];
    begin_feedback_write(feedback);
    feedback->heartbeat_valid = true;
    feedback->nmt_state = data[0];
    feedback->last_heartbeat_ms = canopen_isr_now_ms();
    feedback->heartbeat_rx_count++;
    if (data[0] == 0U) {
        feedback->bootup_count++;
        feedback->tpdo0_valid = false;
        feedback->tpdo1_valid = false;
        feedback->feedback_fresh = false;
        feedback->tpdo1_fresh = false;
    } else if (data[0] == 5U) {
        feedback->heartbeat_operational_seen = true;
    }
    end_feedback_write(feedback);

    service->snapshot.heartbeat_count++;
    service->snapshot.last_heartbeat_state = data[0];
    service->snapshot.last_heartbeat_ms = canopen_isr_now_ms();
}

/* Observe remote-node EMCY through the same CANopenNode RX path as TPDO and
 * heartbeat traffic.  The native exact 0x080 SYNC observer is registered
 * before this broader range observer; explicitly excluding node zero is an
 * additional guard against treating SYNC as a drive fault. */
static void emcy_rx_callback(void *object, void *message)
{
    canopen_master_service_t *service = (canopen_master_service_t *)object;
    CO_CANrxMsg_t *rx_msg = (CO_CANrxMsg_t *)message;
    uint8_t first_node = 0U;
    uint8_t last_node = 0U;
    uint8_t required_mask = 0U;

    if (service == NULL || rx_msg == NULL ||
        !bus_tpdo_node_range(service->snapshot.bus,
                             &first_node,
                             &last_node,
                             &required_mask)) {
        return;
    }
    (void)required_mask;

    const uint16_t cob_id = CO_CANrxMsg_readIdent(rx_msg);
    if (cob_id <= CANOPEN_MASTER_EMCY_BASE ||
        cob_id < (uint16_t)(CANOPEN_MASTER_EMCY_BASE + first_node) ||
        cob_id > (uint16_t)(CANOPEN_MASTER_EMCY_BASE + last_node)) {
        return;
    }

    const uint8_t node_id = (uint8_t)(cob_id - CANOPEN_MASTER_EMCY_BASE);
    if (node_id >= CANOPEN_MASTER_NODE_FEEDBACK_SLOTS) {
        return;
    }

    canopen_node_feedback_t *feedback =
        &service->snapshot.node_feedback[node_id];
    const uint8_t dlc = CO_CANrxMsg_readDLC(rx_msg);
    uint8_t *data = CO_CANrxMsg_readData(rx_msg);
    if (dlc != 8U || data == NULL) {
        begin_feedback_write(feedback);
        feedback->malformed_emcy_count++;
        end_feedback_write(feedback);
        return;
    }

    const uint32_t now_ms = canopen_isr_now_ms();
    const uint16_t error_code = canopen_read_le_u16(&data[0]);
    begin_feedback_write(feedback);
    feedback->emcy_rx_count++;
    feedback->last_emcy_ms = now_ms;
    if (error_code != 0U) {
        feedback->emcy_fault_count++;
        feedback->last_emcy_fault_ms = now_ms;
        feedback->last_emcy_fault_code = error_code;
        feedback->last_emcy_fault_register = data[2];
        feedback->last_emcy_fault_bit = data[3];
        feedback->last_emcy_fault_info = canopen_read_le_u32_exact(&data[4]);
    }
    end_feedback_write(feedback);
}

static uint16_t find_free_canopen_rx_slot(CO_CANmodule_t *module, uint16_t start_index)
{
    if (module == NULL || module->rxArray == NULL) {
        return 0xFFFFU;
    }

    for (uint16_t i = start_index; i < module->rxSize; ++i) {
        if (module->rxArray[i].CANrx_callback == NULL) {
            return i;
        }
    }
    return 0xFFFFU;
}

static void register_bus_tpdo_observers(canopen_master_service_t *service)
{
    uint8_t first_node = 0U;
    uint8_t last_node = 0U;
    uint8_t required_mask = 0U;

    if (service == NULL || co == NULL || co->CANmodule == NULL ||
        !bus_tpdo_node_range(service->snapshot.bus,
                             &first_node,
                             &last_node,
                             &required_mask)) {
        return;
    }

    service->snapshot.tpdo0_observer_registered_mask = 0U;
    service->snapshot.tpdo1_observer_registered_mask = 0U;
    service->snapshot.steer_tpdo_observer_error_mask = 0U;
    service->snapshot.steer_tpdo_observer_ready = false;
    service->snapshot.heartbeat_observer_registered = false;
    service->snapshot.emcy_observer_registered = false;

    uint16_t slot = find_free_canopen_rx_slot(co->CANmodule, 0U);
    if (slot == 0xFFFFU) {
        service->snapshot.steer_tpdo_observer_error_mask = required_mask;
        service->snapshot.tpdo_observer_registration_error_count++;
    } else {
        /* Register TPDO0 as one 0x18x range observer.  This keeps
         * position/velocity feedback on the CANopenNode receive path with low
         * hardware-filter usage.
         */
        CO_ReturnError_t result = CO_CANrxBufferInit(
            co->CANmodule,
            slot,
            (uint16_t)ECU_CANOPEN_TPDO1_BASE,
            ECU_CANOPEN_TPDO0_RANGE_MASK,
            false,
            service,
            steer_tpdo_rx_callback);
        if (result == CO_ERROR_NO) {
            service->snapshot.tpdo0_observer_registered_mask = required_mask;
        } else {
            service->snapshot.steer_tpdo_observer_error_mask = required_mask;
            service->snapshot.tpdo_observer_registration_error_count++;
        }
        /* Field capture showed every 0x28x TPDO1 frame on the analyzer after
         * NMT Operational, while the ECU callback only received 0x18x TPDO0
         * frames.  The HPM CAN acceptance filter path is therefore kept
         * deterministic here: TPDO0 remains one compact range filter, but
         * TPDO1 is registered as exact per-node filters so stateword/fault
         * feedback cannot be lost by a second range filter.
         */
        for (uint8_t node = first_node; node <= last_node; ++node) {
            uint8_t node_mask = (uint8_t)(1U << (node - first_node));
            slot = find_free_canopen_rx_slot(co->CANmodule,
                                             (uint16_t)(slot + 1U));
            if (slot == 0xFFFFU) {
                service->snapshot.steer_tpdo_observer_error_mask |= node_mask;
                service->snapshot.tpdo_observer_registration_error_count++;
                continue;
            }

            result = CO_CANrxBufferInit(
                co->CANmodule,
                slot,
                (uint16_t)(ECU_CANOPEN_TPDO2_BASE + node),
                ECU_CANOPEN_TPDO_EXACT_MASK,
                false,
                service,
                steer_tpdo_rx_callback);
            if (result == CO_ERROR_NO) {
                service->snapshot.tpdo1_observer_registered_mask |= node_mask;
            } else {
                service->snapshot.steer_tpdo_observer_error_mask |= node_mask;
                service->snapshot.tpdo_observer_registration_error_count++;
            }
        }
    }

    service->snapshot.steer_tpdo_observer_ready =
        (service->snapshot.tpdo0_observer_registered_mask & required_mask) ==
            required_mask &&
        (service->snapshot.tpdo1_observer_registered_mask & required_mask) ==
            required_mask &&
        service->snapshot.steer_tpdo_observer_error_mask == 0U;

    slot = find_free_canopen_rx_slot(co->CANmodule, (uint16_t)(slot + 1U));
    if (slot != 0xFFFFU) {
        CO_ReturnError_t heartbeat_result = CO_CANrxBufferInit(
            co->CANmodule,
            slot,
            (uint16_t)CANOPEN_MASTER_HEARTBEAT_BASE,
            CANOPEN_MASTER_HEARTBEAT_RANGE_MASK,
            false,
            service,
            heartbeat_rx_callback);
        service->snapshot.heartbeat_observer_registered =
            heartbeat_result == CO_ERROR_NO;
        if (heartbeat_result != CO_ERROR_NO) {
            service->snapshot.tpdo_observer_registration_error_count++;
        }
    }

    slot = find_free_canopen_rx_slot(co->CANmodule, 0U);
    if (slot != 0xFFFFU) {
        CO_ReturnError_t emcy_result = CO_CANrxBufferInit(
            co->CANmodule,
            slot,
            (uint16_t)CANOPEN_MASTER_EMCY_BASE,
            CANOPEN_MASTER_EMCY_RANGE_MASK,
            false,
            service,
            emcy_rx_callback);
        service->snapshot.emcy_observer_registered =
            emcy_result == CO_ERROR_NO;
        if (emcy_result != CO_ERROR_NO) {
            service->snapshot.tpdo_observer_registration_error_count++;
        }
    } else {
        service->snapshot.tpdo_observer_registration_error_count++;
    }
}

static bool node8_tpdo1_acceptance_workaround_enabled(void)
{
    return ECU_CANOPEN_NODE8_TPDO1_ACCEPTANCE_WORKAROUND != 0U;
}

static void refresh_tpdo_freshness(canopen_master_service_t *service,
                                   uint32_t now_ms)
{
    /* ISR callbacks are the sole writers of node feedback.  Freshness is
     * derived on the reader's local copy in get_node_feedback(), avoiding a
     * task/ISR multi-writer seqlock race.
     */
    (void)service;
    (void)now_ms;
}

bool canopen_master_service_init(canopen_master_service_t *service,
                                 canopen_master_bus_t bus,
                                 uint32_t bitrate,
                                 uint8_t local_node_id,
                                 uint8_t remote_node_id,
                                 uint32_t now_ms)
{
    if (service == NULL || bus >= CANOPEN_MASTER_BUS_COUNT ||
        bitrate == 0U || local_node_id == 0U || remote_node_id == 0U) {
        return false;
    }

    memset(service, 0, sizeof(*service));
    g_canopen_master_debug_control.command = CANOPEN_MASTER_DEBUG_COMMAND_NONE;
    service->can_index = bus_to_index(bus);
    service->snapshot.bus = bus;
    service->snapshot.bitrate = bitrate;
    service->snapshot.local_node_id = local_node_id;
    service->snapshot.remote_node_id = remote_node_id;
    service->last_debug_sequence = g_canopen_master_debug_control.command_sequence;
    service->last_process_ms = now_ms;
    service->next_sdo_ms = now_ms + ECU_CANOPEN_SDO_PERIOD_MS;
    service->periodic_sdo_enabled = true;
    service->sdo_retry_backoff_ms = ECU_OFFLINE_BACKOFF_MIN_MS;
    service->sdo_next_retry_ms = now_ms + ECU_CANOPEN_SDO_PERIOD_MS;
    service->sdo_offline_since_ms = 0U;

    if (!prepare_bus_object_dictionaries()) {
        note_error(service, -ENOMEM);
        return false;
    }

    uint32_t heap_memory_used = 0U;
    s_canopen[service->can_index] = CO_new(NULL, &heap_memory_used);
    if (s_canopen[service->can_index] == NULL) {
        note_error(service, -2);
        return false;
    }

    if (!canopen_master_lock()) {
        note_error(service, -3);
        return false;
    }
    select_stack(service);

    uint8_t physical_bus = bus == CANOPEN_MASTER_BUS_CAN3 ? 3U : 2U;
    bool termination_enable = bus == CANOPEN_MASTER_BUS_CAN3 ?
                              (ECU_CAN3_TERMINATION_ENABLE != 0) :
                              (ECU_CAN2_TERMINATION_ENABLE != 0);
    board_set_can_termination(physical_bus, termination_enable);
    canopen_controller_init(&s_canopen_context[service->can_index],
                            &s_can_info[service->can_index],
                            bitrate,
                            service->can_index);

    CO_CANsetConfigurationMode((void *)&s_canopen_context[service->can_index]);
    CO_CANmodule_disable(co->CANmodule);

    CO_ReturnError_t result = CO_CANinit(co,
                                         &s_canopen_context[service->can_index],
                                         (uint16_t)bitrate);
    if (result != CO_ERROR_NO) {
        note_error(service, (int32_t)result);
        canopen_master_unlock();
        return false;
    }
    expand_canopen_rx_observer_capacity(service);

    /* Install before CO_SDOclient_init. This does not depend on GNU linker
     * wrapping, which the SEGGER linker does not inherit from sdk_ld_options. */
    struct device *dev = &hpm_canopen_dev[service->can_index];
    struct can_driver_api *driver = &s_bus_driver[service->can_index];
    *driver = hpm_can_driver_api;
    driver->add_rx_filter = add_bus_rx_filter;
    driver->remove_rx_filter = remove_bus_rx_filter;
    dev->api = driver;

    uint32_t err_info = 0U;
    result = CO_CANopenInit(co,
                            NULL,
                            NULL,
                            &s_bus_od[service->can_index],
                            NULL,
                            CANOPEN_MASTER_NMT_CONTROL,
                            CANOPEN_MASTER_FIRST_HB_TIME_MS,
                            CANOPEN_MASTER_SDO_SERVER_TIMEOUT_MS,
                            CANOPEN_MASTER_SDO_CLIENT_TIMEOUT_MS,
                            false,
                            local_node_id,
                            &err_info);
    if (result != CO_ERROR_NO) {
        service->snapshot.last_sdo_abort_code = err_info;
        note_error(service, (int32_t)result);
        canopen_master_unlock();
        return false;
    }

    register_bus_tpdo_observers(service);
    CO_CANsetNormalMode(co->CANmodule);
    service->snapshot.initialized = true;
    service->snapshot.can_normal = true;
    service->snapshot.state = CANOPEN_MASTER_STATE_RUNNING;
    service->snapshot.last_error = 0;
    (void)heap_memory_used;
    canopen_master_unlock();
    return true;
}

static void poll_transport_health(canopen_master_service_t *service,
                                  uint32_t now_ms)
{
    enum can_state state = CAN_STATE_STOPPED;
    struct can_bus_err_cnt error_count = {0};

    if (service == NULL || service->can_index >= CANOPEN_MASTER_BUS_COUNT) {
        return;
    }
    if (hpm_can_get_state(
            (const struct device *)&hpm_canopen_dev[service->can_index],
            &state,
            &error_count) != 0) {
        return;
    }

    service->snapshot.can_state = (uint8_t)state;
    service->snapshot.can_tx_error_count = error_count.tx_err_cnt;
    service->snapshot.can_rx_error_count = error_count.rx_err_cnt;

    /* Every CANopen transmit path (realtime PDO, group/feedback SYNC, NMT and
     * SDO) shares the HPM primary TX buffer.  A missing ACK can leave that
     * buffer occupied without immediately reporting BUS_OFF.  Bound this state
     * independently of the current software owner so one untracked background
     * frame cannot make all later RPDO submissions defer forever.
     */
    if (primary_tx_idle(service)) {
        service->primary_tx_busy_since_ms = 0U;
    } else if (service->primary_tx_busy_since_ms == 0U) {
        service->primary_tx_busy_since_ms = now_ms != 0U ? now_ms : 1U;
    } else if ((uint32_t)(now_ms - service->primary_tx_busy_since_ms) >=
                   CANOPEN_MASTER_PDO_TX_TIMEOUT_MS) {
        service->snapshot.primary_tx_stall_count++;
        service->snapshot.last_primary_tx_stall_ms = now_ms;
        if (service->pdo_in_flight) {
            fail_active_pdo_group(service,
                                  &service->pdo_in_flight_request,
                                  -ETIMEDOUT,
                                  now_ms);
        } else if (pdo_group_is_active(service)) {
            fail_active_pdo_group_without_request(
                service,
                -ETIMEDOUT,
                CANOPEN_MASTER_PDO_FAIL_TX_TIMEOUT,
                now_ms);
        }
        service->snapshot.can_normal = false;
        service->snapshot.state = CANOPEN_MASTER_STATE_ERROR;
        service->snapshot.last_error = -ETIMEDOUT;
    }

    if (state == CAN_STATE_BUS_OFF) {
        if (!service->bus_off_active) {
            service->snapshot.bus_off_count++;
            service->bus_off_active = true;
        }
        if (service->pdo_in_flight) {
            fail_active_pdo_group(service,
                                  &service->pdo_in_flight_request,
                                  -ENETUNREACH,
                                  now_ms);
        } else if (pdo_group_is_active(service)) {
            fail_active_pdo_group_without_request(
                service,
                -ENETUNREACH,
                CANOPEN_MASTER_PDO_FAIL_TX_ERROR_EVENT,
                now_ms);
        }
        service->snapshot.can_normal = false;
        service->snapshot.state = CANOPEN_MASTER_STATE_ERROR;
        service->snapshot.last_error = -ENETUNREACH;
    } else if (state == CAN_STATE_ERROR_ACTIVE ||
               state == CAN_STATE_ERROR_WARNING ||
               state == CAN_STATE_ERROR_PASSIVE) {
        service->bus_off_active = false;
    }

    /* Never erase an active group's failure evidence.  Once the device layer
     * has observed/cancelled it, an idle bus owner may rebuild only the local
     * controller.  Failed rebuilds stay retryable with a bounded backoff.
     */
    if (!service->snapshot.can_normal &&
        canopen_master_service_realtime_pdo_idle(service) &&
        (int32_t)(now_ms - service->next_transport_recovery_ms) >= 0) {
        canopen_master_service_cancel_realtime_pdo(service);
        (void)canopen_master_service_recover_transport(service);
    }
}

void canopen_master_service_process(canopen_master_service_t *service,
                                    uint32_t now_ms)
{
    canopen_master_service_process_realtime_pdo(service, now_ms);
    canopen_master_service_process_background(service, now_ms);
}

void canopen_master_service_process_realtime_pdo(canopen_master_service_t *service,
                                                 uint32_t now_ms)
{
    if (service == NULL || !service->snapshot.initialized ||
        service->can_index >= CANOPEN_MASTER_BUS_COUNT) {
        return;
    }

    service->callback_now_ms = now_ms;
    poll_transport_health(service, now_ms);
    if (!service->snapshot.can_normal) {
        if (!canopen_master_service_realtime_pdo_idle(service)) {
            process_pdo_tx_queue(service, now_ms);
        }
        return;
    }

    /* Realtime PDO scheduling intentionally avoids the CANopenNode global lock.
     * The scheduler only touches this service instance, the service-owned HPM
     * CAN device, and short critical sections around its own software FIFO.
     * SDO/NMT/CO_process background work is handled by
     * canopen_master_service_process_background() and is gated out while a PDO
     * frame or group is active.  This prevents CAN3 or diagnostic SDO work from
     * stretching CAN2 steering RPDO groups into visible joystick lag.
     */
    process_pdo_tx_queue(service, now_ms);
    refresh_tpdo_freshness(service, now_ms);
}

void canopen_master_service_process_background(canopen_master_service_t *service,
                                               uint32_t now_ms)
{
    if (service == NULL || !service->snapshot.initialized ||
        service->can_index >= CANOPEN_MASTER_BUS_COUNT) {
        return;
    }

    service->callback_now_ms = now_ms;
    if (service->pdo_in_flight ||
        service->sync_in_flight ||
        service->pdo_queue_count != 0U ||
        pdo_group_is_active(service) ||
        !primary_tx_idle(service)) {
        return;
    }

    if (!canopen_master_lock()) {
        return;
    }
    select_stack(service);
    if (co == NULL) {
        canopen_master_unlock();
        return;
    }

    if (service->pdo_in_flight || service->sync_in_flight) {
        /* TX-complete flags are controller-level, not PDO-specific.  While a
         * realtime PDO or commissioning SYNC is in-flight, do not start
         * unrelated CANopenNode SDO/NMT transmissions that could produce a
         * TX-complete event and be mistaken for that realtime frame.
         */
        canopen_master_unlock();
        return;
    }

    uint32_t elapsed_us = elapsed_us_since(now_ms, &service->last_process_ms);

    /* Debug commands are sequence-gated and may be issued from a debugger while
     * the periodic diagnostic upload state machine is active.  Check them
     * before servicing the current SDO state so manual bench commands cannot be
     * starved by the cyclic upload sweep.
     */
    if (!service->downloads_inhibited) {
        handle_debug_command(service);
    }

    if (service->sdo_download_active && service->downloads_inhibited) {
        /* The stack is selected and locked here. Never progress an old
         * enable/calibration transaction after its owner requested a stop. */
        CO_SDOclientClose(&co->SDOclient[0]);
        service->sdo_download_active = false;
        service->snapshot.sdo_download_abort_count++;
    } else if (service->sdo_download_active) {
        finish_sdo_download(service, elapsed_us);
    } else if (service->sdo_active) {
        finish_sdo_upload(service, elapsed_us);
    } else {
        canopen_master_sdo_write_request_t request;
        canopen_master_sdo_read_request_t read_request;
        if (pop_queued_sdo(service, &request)) {
            (void)start_sdo_download(service, &request);
        } else if (pop_queued_sdo_read(service, &read_request)) {
            (void)start_sdo_upload(service,
                                   read_request.node_id,
                                   read_request.index,
                                   read_request.subindex);
        } else if (service->periodic_sdo_enabled &&
                   now_ms >= service->next_sdo_ms &&
                   now_ms >= service->sdo_next_retry_ms) {
            const canopen_master_sdo_query_t *query = &s_sdo_queries[service->next_query];
            service->next_sdo_ms = now_ms + ECU_CANOPEN_SDO_PERIOD_MS;
            (void)start_sdo_upload(service,
                                   service->snapshot.remote_node_id,
                                   query->index,
                                   query->subindex);
            service->next_query++;
            if (service->next_query >= (sizeof(s_sdo_queries) / sizeof(s_sdo_queries[0]))) {
                service->next_query = 0U;
            }
        }
    }

    uint32_t timer_next_us = 1000U;
    (void)CO_process(co, false, elapsed_us, &timer_next_us);
    service->snapshot.process_count++;
    canopen_master_unlock();
}

bool canopen_master_service_send_sync(canopen_master_service_t *service,
                                      uint32_t now_ms)
{
    if (service == NULL || !service->snapshot.initialized ||
        !service->snapshot.can_normal ||
        service->can_index >= CANOPEN_MASTER_BUS_COUNT ||
        service->pdo_in_flight ||
        service->pdo_queue_count != 0U ||
        pdo_group_is_active(service) ||
        service->sync_in_flight) {
        return false;
    }
    return send_sync_frame(service, now_ms, true);
}

bool canopen_master_service_send_feedback_sync(canopen_master_service_t *service,
                                               uint32_t now_ms)
{
    if (service == NULL || !service->snapshot.initialized ||
        !service->snapshot.can_normal ||
        service->can_index >= CANOPEN_MASTER_BUS_COUNT ||
        service->pdo_in_flight ||
        service->pdo_queue_count != 0U ||
        pdo_group_is_active(service)) {
        return false;
    }

    /* Feedback-only SYNC is a TPDO sampling trigger, not an actuator PDO group
     * ordering primitive.  It must not occupy sync_in_flight, otherwise a lost
     * or delayed controller TX-complete flag can throttle TPDO refresh for
     * seconds and make healthy drive feedback appear stale.  Operator/service
     * callers that explicitly need strict SYNC TX-complete observation still use
     * canopen_master_service_send_sync(); realtime motion groups are ordered by
     * their own PDO phase state and must not let SYNC TX-complete block the next
     * actuator phase.
     */
    return send_sync_frame(service, now_ms, false);
}

bool canopen_master_service_get_node_feedback(const canopen_master_service_t *service,
                                              uint8_t node_id,
                                              canopen_node_feedback_t *out)
{
    if (service == NULL || out == NULL ||
        node_id >= CANOPEN_MASTER_NODE_FEEDBACK_SLOTS) {
        return false;
    }
    const canopen_node_feedback_t *src = &service->snapshot.node_feedback[node_id];
    for (uint8_t attempt = 0U; attempt < 3U; ++attempt) {
        uint32_t sequence_before =
            __atomic_load_n(&src->feedback_sequence, __ATOMIC_ACQUIRE);
        if ((sequence_before & 1U) != 0U) {
            continue;
        }
        *out = *src;
        uint32_t sequence_after =
            __atomic_load_n(&src->feedback_sequence, __ATOMIC_ACQUIRE);
        if (sequence_before == sequence_after &&
            (sequence_before & 1U) == 0U) {
            uint32_t now_ms = canopen_reader_now_ms(service);
            out->feedback_fresh =
                out->tpdo0_valid &&
                (uint32_t)(now_ms - out->last_tpdo0_ms) <=
                    ECU_STEER_REMOTE_COMMISSION_FEEDBACK_TIMEOUT_MS;
            out->tpdo1_fresh =
                out->tpdo1_valid &&
                (uint32_t)(now_ms - out->last_tpdo1_ms) <=
                    ECU_CANOPEN_TPDO1_STATUS_TIMEOUT_MS;
            if (node_id == ECU_CANOPEN_STEER_RR_NODE_ID &&
                node8_tpdo1_acceptance_workaround_enabled() &&
                out->feedback_fresh && !out->tpdo1_fresh &&
                out->tpdo1_rx_count == 0U) {
                /* A 6041 readback is not a TPDO1 current/fault sample. */
                taskENTER_CRITICAL();
                if (service->node8_status_valid &&
                    service->node8_status_boot_count == out->bootup_count &&
                    (uint32_t)(now_ms - service->node8_status_ms) <=
                        ECU_CANOPEN_TPDO1_STATUS_TIMEOUT_MS) {
                    out->statusword = service->node8_statusword;
                    out->statusword_sdo_ms = service->node8_status_ms;
                    out->statusword_from_sdo = true;
                }
                taskEXIT_CRITICAL();
            }
            return true;
        }
    }
    memset(out, 0, sizeof(*out));
    return false;
}

bool canopen_master_service_steer_tpdo_observers_ready(const canopen_master_service_t *service)
{
    return service != NULL &&
           service->snapshot.bus == CANOPEN_MASTER_BUS_CAN2 &&
           service->snapshot.steer_tpdo_observer_ready;
}

void canopen_master_service_get_snapshot(const canopen_master_service_t *service,
                                         canopen_master_snapshot_t *out)
{
    if (service == NULL || out == NULL) {
        return;
    }
    *out = service->snapshot;
    memset(out->node_feedback, 0, sizeof(out->node_feedback));
    for (uint8_t node = 0U; node < CANOPEN_MASTER_NODE_FEEDBACK_SLOTS; ++node) {
        canopen_node_feedback_t feedback;
        if (canopen_master_service_get_node_feedback(service, node, &feedback)) {
            out->node_feedback[node] = feedback;
        }
    }
}
