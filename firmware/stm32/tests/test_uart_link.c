/* PC test for the DMA buffers, with a mock UART. Run from firmware/stm32:
 * gcc -std=c11 -Wall -Wextra -Itests/mock_uart -ICore/Inc tests/test_uart_link.c Core/Src/uart_link.c Core/Src/protocol.c -o test_uart_link && ./test_uart_link */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "mock_uart/stm32f4xx_hal.h"   /* not the motor mock in tests/ */
#include "protocol.h"
#include "uart_link.h"

static DMA_HandleTypeDef dma_rx = {HAL_DMA_STATE_READY, 0};
UART_HandleTypeDef huart6 = {HAL_UART_STATE_READY, HAL_UART_STATE_READY, &dma_rx};

static uint8_t *rx_mem; static uint16_t rx_size;
static const uint8_t *tx_mem; static uint16_t tx_size;

HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *h, uint8_t *data, uint16_t size)
{
    if (h->RxState != HAL_UART_STATE_READY || h->hdmarx->State != HAL_DMA_STATE_READY) return HAL_BUSY;
    rx_mem = data; rx_size = size;
    h->hdmarx->NDTR = size;
    h->hdmarx->State = HAL_DMA_STATE_BUSY;
    h->RxState = HAL_UART_STATE_BUSY_RX;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h, const uint8_t *data, uint16_t size)
{
    assert(size > 0);
    if (h->gState != HAL_UART_STATE_READY) return HAL_BUSY;
    tx_mem = data; tx_size = size;
    h->gState = HAL_UART_STATE_BUSY_TX;
    return HAL_OK;
}

/* A byte arrives from the Pi (lost if receiving is stopped). */
static void arrive(uint8_t b)
{
    if (dma_rx.State != HAL_DMA_STATE_BUSY) return;
    rx_mem[rx_size - dma_rx.NDTR] = b;
    if (--dma_rx.NDTR == 0) dma_rx.NDTR = rx_size;         /* circular */
}

/* The DMA finishes sending. Bytes are read now, as the hardware does, so
 * overwriting them too early would be seen. */
static size_t finish_send(uint8_t *wire)
{
    if (huart6.gState != HAL_UART_STATE_BUSY_TX) return 0;
    memcpy(wire, tx_mem, tx_size);
    huart6.gState = HAL_UART_STATE_READY;
    return tx_size;
}

static void test_receive(void)
{
    uint8_t out[64], next_in = 0, next_out = 0;
    for (int k = 0; k < 1000; k++) {                       /* wraps many times */
        int n = (k * 7) % 60;
        for (int i = 0; i < n; i++) arrive(next_in++);
        uart_link_poll();
        size_t got = uart_link_read(out, sizeof out);
        assert(got == (size_t)n);
        for (size_t i = 0; i < got; i++) assert(out[i] == next_out++);
    }
    arrive(1); arrive(2); arrive(3);                       /* small reads */
    assert(uart_link_read(out, 2) == 2 && out[0] == 1 && out[1] == 2);
    assert(uart_link_read(out, 2) == 1 && out[0] == 3);
    assert(uart_link_rx_restarts() == 0);
}

static void test_error_recovery(void)
{
    uint8_t out[8];
    arrive(10); arrive(11);
    huart6.RxState = HAL_UART_STATE_READY;                 /* error interrupt */
    dma_rx.State = HAL_DMA_STATE_ABORT;                    /* DMA still stopping */
    uart_link_poll();
    assert(uart_link_rx_restarts() == 0);
    dma_rx.State = HAL_DMA_STATE_READY;
    uart_link_poll();                                      /* unread bytes first */
    assert(uart_link_rx_restarts() == 0);
    assert(uart_link_read(out, 8) == 2 && out[0] == 10 && out[1] == 11);
    uart_link_poll();
    assert(uart_link_rx_restarts() == 1);
    assert(uart_link_read(out, 8) == 0);
    arrive(12);
    assert(uart_link_read(out, 8) == 1 && out[0] == 12);
}

static void test_send(void)
{
    uint8_t frame[PROTOCOL_MAX_FRAME], wire[UART_LINK_TX_SIZE];
    protocol_parser_t p;
    protocol_frame_t f;
    int queued = 0, received = 0;
    const int32_t ticks[4] = {1, 2, 3, 4};
    const float speed[4] = {0};

    protocol_parser_init(&p);
    for (int k = 0; k < 2000; k++) {
        /* Queue faster than it is sent, so the queue fills and refuses. */
        size_t len = protocol_write_feedback(frame, (uint32_t)queued, ticks, speed);
        if (k < 1900 && uart_link_write(frame, len)) queued++;
        uart_link_poll();
        if (k % 3 == 0) {
            size_t n = finish_send(wire);
            for (size_t i = 0; i < n; i++) {
                protocol_parser_push(&p, wire[i]);
                while (protocol_parser_next(&p, &f)) {
                    uint32_t t = f.payload[0] | (uint32_t)f.payload[1] << 8;
                    assert(t == (uint32_t)received);       /* in order, none lost */
                    received++;
                }
            }
        }
    }
    printf("sent %d frames, received %d\n", queued, received);
    assert(queued > 500 && queued < 1900 && received == queued && p.crc_errors == 0);

    uint8_t big[UART_LINK_TX_SIZE + 1] = {0};
    assert(!uart_link_write(big, sizeof big));
    assert(uart_link_write(big, sizeof big - 1));
    assert(!uart_link_write(big, 1));
}

int main(void)
{
    assert(uart_link_init());
    test_receive();
    test_error_recovery();
    test_send();
    puts("ALL TESTS PASSED");
    return 0;
}
