#include "cdc_dxl_bridge.h"

#include "bridge_engine.h"
#include "usbd_cdc_if.h"

#include <string.h>

#define CDC_DXL_RX_QUEUE_SIZE 4096U
#define CDC_DXL_RX_QUEUE_MASK (CDC_DXL_RX_QUEUE_SIZE - 1U)
#define CDC_DXL_TX_CHUNK_SIZE 512U

static uint8_t s_rx_queue[CDC_DXL_RX_QUEUE_SIZE];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static uint8_t s_uart_tx[CDC_DXL_TX_CHUNK_SIZE] __attribute__((aligned(32)));
static uint8_t s_usb_tx[CDC_DXL_TX_CHUNK_SIZE];
/* Published by EP0 after its OUT data stage, consumed in the bridge loop.
 * The queue boundary separates bytes accepted before and after the request. */
static volatile uint32_t s_baud_ticket;
static volatile uint32_t s_requested_baud;
static volatile uint32_t s_baud_deadline_ms;
static volatile uint16_t s_baud_tx_boundary;
static uint8_t s_uart_tx_active;
static volatile uint8_t s_usb_tx_active;
static uint16_t s_usb_tx_length;
static volatile uint8_t s_usb_out_needs_rearm;
static uint8_t s_data_port_open;
static uint8_t s_requested_route;
static uint8_t s_applied_route;
static uint8_t s_route_state;
static uint8_t s_route_last_error;
static uint32_t s_route_switch_count;
static uint32_t s_route_reject_count;

static void put_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
    data[2] = (uint8_t)(value >> 16U);
    data[3] = (uint8_t)(value >> 24U);
}

static uint16_t queue_free(void)
{
    return (uint16_t)((s_rx_tail - s_rx_head - 1U) & CDC_DXL_RX_QUEUE_MASK);
}

static void process_uart_tx(void)
{
    if (s_uart_tx_active && bridge_engine_broadcast_tx_ready()) {
        s_uart_tx_active = 0U;
    }
    uint16_t head = s_rx_head;
    if (s_requested_baud != 0U) {
        head = s_baud_tx_boundary;
    }
    if (s_uart_tx_active || head == s_rx_tail) {
        return;
    }

    uint16_t tail = s_rx_tail;
    uint16_t length = (head > tail)
        ? (uint16_t)(head - tail)
        : (uint16_t)(CDC_DXL_RX_QUEUE_SIZE - tail);
    const uint16_t capacity = sizeof(s_uart_tx);
    if (length > capacity) {
        length = capacity;
    }
    memcpy(s_uart_tx, &s_rx_queue[tail], length);
    uint8_t accepted = bridge_engine_broadcast_write(s_uart_tx, length);
    if (!accepted) {
        return;
    }
    s_rx_tail = (uint16_t)((tail + length) & CDC_DXL_RX_QUEUE_MASK);
    s_uart_tx_active = 1U;
}

static void process_usb_tx(void)
{
    if (s_usb_tx_active || !CDC_TransmitPortReady_FS(K1_CDC_BROADCAST_PORT)) {
        return;
    }
    if (s_usb_tx_length == 0U) {
        s_usb_tx_length = bridge_engine_broadcast_read(s_usb_tx, sizeof(s_usb_tx));
        if (s_usb_tx_length == 0U) {
            return;
        }
    }
    /* USB IN completion may preempt the submitter before it returns. */
    s_usb_tx_active = 1U;
    if (CDC_TransmitPort_FS(K1_CDC_BROADCAST_PORT, s_usb_tx, s_usb_tx_length) == USBD_OK) {
        s_usb_tx_length = 0U;
    } else {
        s_usb_tx_active = 0U;
    }
}

void CDC_Dxl_Init(void)
{
    bridge_usb_select(K1_VCP_DEFAULT_MASK);
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_uart_tx_active = 0U;
    s_usb_tx_active = 0U;
    s_usb_tx_length = 0U;
    s_usb_out_needs_rearm = 0U;
    s_data_port_open = 0U;
    s_requested_route = K1_VCP_DEFAULT_MASK;
    s_applied_route = K1_VCP_DEFAULT_MASK;
    s_route_state = K1_VCP_ROUTE_STATE_READY;
    s_route_last_error = K1_VCP_ROUTE_ERROR_NONE;
}

/* Upper bound for old 8N1 bytes in the USB queue and the UART DMA chunk.
 * Both counts are bounded by the bridge buffers. */
uint32_t CDC_Dxl_BaudTimeoutMs(uint32_t old_baud, uint16_t pending_bytes)
{
    if (old_baud == 0U) {
        return 0U;
    }
    return 30U + (pending_bytes * 10000U + old_baud - 1U) / old_baud;
}

uint8_t CDC_Dxl_SetLineCoding(uint32_t baud_hz)
{
    uint16_t boundary = s_rx_head;
    uint16_t queued = (boundary - s_rx_tail) & CDC_DXL_RX_QUEUE_MASK;
    if (!bridge_engine_usb_debug_active() || !bridge_baud_supported(baud_hz)) {
        return USBD_FAIL;
    }
    uint32_t timeout_ms = CDC_Dxl_BaudTimeoutMs(bridge_usb_slowest_baud(),
                                                queued + CDC_DXL_TX_CHUNK_SIZE);
    if (timeout_ms == 0U) {
        return USBD_FAIL;
    }
    s_baud_tx_boundary = boundary;
    s_baud_deadline_ms = HAL_GetTick() + timeout_ms;
    s_requested_baud = baud_hz;
    return USBD_BUSY; /* EP0 status is completed by the bridge loop. */
}

void CDC_Dxl_CancelLineCoding(void)
{
    /* A new SETUP supersedes the preceding control transfer. */
    s_requested_baud = 0U;
    s_baud_ticket++;
}

static void service_line_coding(void)
{
    uint32_t ticket = s_baud_ticket;
    uint32_t baud = s_requested_baud;
    if (baud == 0U) {
        return;
    }
    uint8_t applied = s_rx_tail == s_baud_tx_boundary && !s_uart_tx_active &&
                      bridge_engine_broadcast_set_baud(baud);
    if (!applied && (int32_t)(HAL_GetTick() - s_baud_deadline_ms) < 0) {
        return;
    }
    /* Keep SETUP/reset from reclaiming EP0 between validation and status.
     * UART polling, copying and reconfiguration run with interrupts enabled. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (ticket == s_baud_ticket && baud == s_requested_baud) {
        s_requested_baud = 0U;
        CDC_CompleteLineCoding_FS(applied);
    }
    __set_PRIMASK(mask);
}

void CDC_Dxl_SetControlLineState(uint16_t state)
{
    s_data_port_open = (state & 0x0001U) ? 1U : 0U;
}

static uint8_t reject_route(uint8_t error)
{
    s_route_state = K1_VCP_ROUTE_STATE_ERROR;
    s_route_last_error = error;
    s_route_reject_count++;
    return 0U;
}

uint8_t CDC_Dxl_RequestRoute(uint8_t route)
{
    if (route == 0U || (route & ~K1_VCP_VALID_MASK) != 0U) {
        return reject_route(K1_VCP_ROUTE_ERROR_INVALID);
    }
    if (route == s_applied_route) {
        s_requested_route = route;
        s_route_state = K1_VCP_ROUTE_STATE_READY;
        s_route_last_error = K1_VCP_ROUTE_ERROR_NONE;
        return 1U;
    }
    if (s_data_port_open || s_requested_baud != 0U) {
        return reject_route(K1_VCP_ROUTE_ERROR_DATA_PORT_OPEN);
    }
    if (s_uart_tx_active || s_usb_tx_active || s_usb_tx_length != 0U) {
        return reject_route(K1_VCP_ROUTE_ERROR_TX_BUSY);
    }
    if (s_rx_head != s_rx_tail) {
        return reject_route(K1_VCP_ROUTE_ERROR_RX_PENDING);
    }

    if (!bridge_engine_broadcast_tx_ready()) {
        return reject_route(K1_VCP_ROUTE_ERROR_TX_BUSY);
    }
    /* A byte already in the unselected ring has no USB consumer. Waiting
     * for it to drain deadlocks the switch. All channels start a new RX
     * epoch on acquisition. Still reject an active UART on either side. */
    if (bridge_engine_broadcast_rx_busy()) {
        return reject_route(K1_VCP_ROUTE_ERROR_RX_PENDING);
    }
    s_route_state = K1_VCP_ROUTE_STATE_SWITCHING;
    bridge_usb_select(route);
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_usb_out_needs_rearm = 0U;
    s_requested_route = route;
    s_applied_route = route;
    s_route_state = K1_VCP_ROUTE_STATE_READY;
    s_route_last_error = K1_VCP_ROUTE_ERROR_NONE;
    s_route_switch_count++;
    return 1U;
}

uint8_t CDC_Dxl_ReadRouteStatus(uint16_t address, uint8_t *data,
                                uint16_t length)
{
    uint8_t snapshot[K1_VCP_ROUTE_STATUS_SIZE] = {0U};
    if (data == NULL || length == 0U || address < K1_VCP_ROUTE_BASE_ADDR ||
        (uint32_t)address + length >
            K1_VCP_ROUTE_BASE_ADDR + K1_VCP_ROUTE_STATUS_SIZE) {
        return 0U;
    }
    snapshot[0] = s_requested_route;
    snapshot[1] = s_applied_route;
    snapshot[2] = s_route_state;
    snapshot[3] = s_route_last_error;
    put_u32_le(&snapshot[4], s_route_switch_count);
    put_u32_le(&snapshot[8], s_route_reject_count);
    memcpy(data, &snapshot[address - K1_VCP_ROUTE_BASE_ADDR], length);
    return 1U;
}

void CDC_Dxl_GetRouteDiagnostics(uint8_t *state, uint8_t *last_error,
                                 uint32_t *reject_count)
{
    if (state != NULL) {
        *state = s_route_state;
    }
    if (last_error != NULL) {
        *last_error = s_route_last_error;
    }
    if (reject_count != NULL) {
        *reject_count = s_route_reject_count;
    }
}

uint8_t CDC_Dxl_Receive(const uint8_t *data, uint16_t length)
{
    if (data == NULL || length > queue_free()) {
        s_usb_out_needs_rearm = 1U;
        return 0U;
    }
    const uint16_t head = s_rx_head;
    const uint16_t contiguous = CDC_DXL_RX_QUEUE_SIZE - head;
    const uint16_t first = length < contiguous ? length : contiguous;
    memcpy(s_rx_queue + head, data, first);
    if (first < length) {
        memcpy(s_rx_queue, data + first, length - first);
    }
    __DMB();
    s_rx_head = (uint16_t)((head + length) & CDC_DXL_RX_QUEUE_MASK);
    if (queue_free() < APP_RX_DATA_SIZE) {
        s_usb_out_needs_rearm = 1U;
        return 0U;
    }
    return 1U;
}

void CDC_Dxl_TransmitComplete(void)
{
    s_usb_tx_active = 0U;
}

void CDC_Dxl_Process(void)
{
    if (!bridge_engine_usb_debug_active()) {
        service_line_coding();
        return;
    }
    bridge_engine_run();
    process_uart_tx();
    process_usb_tx();
    service_line_coding();
    if (s_usb_out_needs_rearm && queue_free() >= APP_RX_DATA_SIZE) {
        /* OUT completion can interrupt the arm call and request another pause. */
        s_usb_out_needs_rearm = 0U;
        __DMB();
        if (CDC_RearmRxPort_FS(K1_CDC_BROADCAST_PORT) != USBD_OK) {
            s_usb_out_needs_rearm = 1U;
        }
    }
}
