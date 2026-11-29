#ifndef I2C_DIAG_H
#define I2C_DIAG_H

#include "stm32f3xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Check SHT45 (0x44) and SGP41 (0x59) readiness on I2C1 and print diagnostics to UART.
 *
 * If either expected sensor NACKs, sweeps 7-bit addresses 0x03..0x77 so wiring,
 * pull-up, or address issues are visible immediately on the ST-LINK VCP terminal.
 */
void i2c_diag_scan_once(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart_debug);

#ifdef __cplusplus
}
#endif

#endif /* I2C_DIAG_H */
