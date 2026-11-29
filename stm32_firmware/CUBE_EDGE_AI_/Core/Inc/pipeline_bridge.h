#ifndef PIPELINE_BRIDGE_H
#define PIPELINE_BRIDGE_H

#include "stm32f3xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize C++17 SensorPipeline DMA FSM and enable Cortex-M4 DWT cycle counter.
 */
void pipeline_init(I2C_HandleTypeDef *hi2c,
                   UART_HandleTypeDef *huart_esp,
                   UART_HandleTypeDef *huart_dbg);

/**
 * @brief Process deferred I2C DMA IRQ events, advance FSM timers, and log telemetry over USART3.
 *
 * Call continuously inside the main superloop. Non-blocking except for brief UART4/USART3
 * framing output after a sample cycle finishes.
 */
void pipeline_tick(void);

#ifdef __cplusplus
}
#endif

#endif /* PIPELINE_BRIDGE_H */
