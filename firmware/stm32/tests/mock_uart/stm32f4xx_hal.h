/* Minimal UART + DMA mock for test_uart_link.c. Never copy into Core. */
#ifndef MOCK_UART_HAL_H
#define MOCK_UART_HAL_H
#include <stdint.h>
typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
enum { HAL_UART_STATE_READY = 0x20, HAL_UART_STATE_BUSY_TX = 0x21, HAL_UART_STATE_BUSY_RX = 0x22 };
enum { HAL_DMA_STATE_READY = 1, HAL_DMA_STATE_BUSY = 2, HAL_DMA_STATE_ABORT = 5 };
typedef struct { volatile uint32_t State, NDTR; } DMA_HandleTypeDef;
typedef struct { volatile uint32_t gState, RxState; DMA_HandleTypeDef *hdmarx; } UART_HandleTypeDef;
#define __HAL_DMA_GET_COUNTER(h) ((h)->NDTR)
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *h, uint8_t *data, uint16_t size);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h, const uint8_t *data, uint16_t size);
#endif
