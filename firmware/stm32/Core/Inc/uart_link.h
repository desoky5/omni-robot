/**
 * @file uart_link.h
 * @brief Bytes to and from the Pi over USART6 with DMA (owner: Omar).
 *
 * Nothing here blocks. Call every function from the main loop only.
 */
#ifndef UART_LINK_H
#define UART_LINK_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Received bytes wait here until they are read. 256 bytes fill in 22 ms at
 * 115200 baud, so the main loop must never take that long. */
#define UART_LINK_RX_SIZE 256u
/* Bytes waiting to be sent. Holds 6 FEEDBACK frames. */
#define UART_LINK_TX_SIZE 256u

/** Start receiving. Call once after MX_USART6_UART_Init(). */
bool uart_link_init(void);
/** Call every main loop: sends queued bytes, restarts receive after an error. */
void uart_link_poll(void);
/** Copy up to max received bytes to out. Returns how many, 0 if none. */
size_t uart_link_read(uint8_t *out, size_t max);
/** Queue a whole frame. False (nothing queued) if there is no room. */
bool uart_link_write(const uint8_t *data, size_t len);
/** How many times receiving was restarted after a UART error. */
uint32_t uart_link_rx_restarts(void);
#endif
