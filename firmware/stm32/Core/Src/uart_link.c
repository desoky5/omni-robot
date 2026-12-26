/** @file uart_link.c */
#include "stm32f4xx_hal.h"
#include "uart_link.h"

extern UART_HandleTypeDef huart6;      /* created by CubeMX in main.c */

/* Receive: DMA writes round and round, we follow behind it. */
static uint8_t  rx_buf[UART_LINK_RX_SIZE];
static size_t   rx_tail;               /* next byte to read */
static uint32_t rx_restarts;

/* Send: a ring of queued bytes. DMA takes one straight piece at a time. */
static uint8_t  tx_buf[UART_LINK_TX_SIZE];
static size_t   tx_tail;               /* first byte not sent yet */
static size_t   tx_count;              /* bytes queued, including in_flight */
static size_t   in_flight;             /* bytes DMA is sending now */

static bool start_receive(void)
{
    rx_tail = 0;
    return HAL_UART_Receive_DMA(&huart6, rx_buf, UART_LINK_RX_SIZE) == HAL_OK;
}

/* Where DMA will write next. Its counter counts down from the buffer size. */
static size_t rx_head(void)
{
    return (UART_LINK_RX_SIZE - __HAL_DMA_GET_COUNTER(huart6.hdmarx)) % UART_LINK_RX_SIZE;
}

bool uart_link_init(void)
{
    tx_tail = tx_count = in_flight = 0;
    rx_restarts = 0;
    return start_receive();
}

void uart_link_poll(void)
{
    /* HAL stops receiving after any noise, framing or overrun error. Read what
     * already arrived, wait until DMA has really stopped, then start again. */
    if (huart6.RxState == HAL_UART_STATE_READY &&
        huart6.hdmarx->State == HAL_DMA_STATE_READY &&
        rx_head() == rx_tail) {
        if (start_receive()) rx_restarts++;
    }

    if (huart6.gState != HAL_UART_STATE_READY) return;     /* still sending */
    tx_tail = (tx_tail + in_flight) % UART_LINK_TX_SIZE;
    tx_count -= in_flight;
    in_flight = 0;
    if (tx_count == 0) return;

    size_t n = UART_LINK_TX_SIZE - tx_tail;                /* up to the end */
    if (n > tx_count) n = tx_count;
    if (HAL_UART_Transmit_DMA(&huart6, tx_buf + tx_tail, (uint16_t)n) == HAL_OK) {
        in_flight = n;
    }
}

size_t uart_link_read(uint8_t *out, size_t max)
{
    size_t head = rx_head();
    size_t n = 0;
    while (n < max && rx_tail != head) {
        out[n++] = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1) % UART_LINK_RX_SIZE;
    }
    return n;
}

bool uart_link_write(const uint8_t *data, size_t len)
{
    if (len > UART_LINK_TX_SIZE - tx_count) return false;
    for (size_t i = 0; i < len; i++) {
        tx_buf[(tx_tail + tx_count + i) % UART_LINK_TX_SIZE] = data[i];
    }
    tx_count += len;
    return true;
}

uint32_t uart_link_rx_restarts(void)
{
    return rx_restarts;
}
