#include "i2c_diag.h"

#include <stdio.h>
#include <string.h>

#define DIAG_SHT45_ADDR_7BIT 0x44U
#define DIAG_SGP41_ADDR_7BIT 0x59U
#define DIAG_I2C_TRIALS      2U
#define DIAG_I2C_TIMEOUT_MS  25U
#define DIAG_UART_TIMEOUT_MS 100U

static void diag_uart_print(UART_HandleTypeDef *huart, const char *msg)
{
    if (huart == NULL || msg == NULL) {
        return;
    }
    HAL_UART_Transmit(huart, (const uint8_t *)msg, (uint16_t)strlen(msg), DIAG_UART_TIMEOUT_MS);
}

static int diag_probe_addr(I2C_HandleTypeDef *hi2c, uint8_t addr_7bit)
{
    const uint16_t addr_8bit = (uint16_t)((uint16_t)addr_7bit << 1U);
    return (HAL_I2C_IsDeviceReady(hi2c, addr_8bit, DIAG_I2C_TRIALS, DIAG_I2C_TIMEOUT_MS) == HAL_OK) ? 1 : 0;
}

void i2c_diag_scan_once(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart_debug)
{
    if (hi2c == NULL || huart_debug == NULL) {
        return;
    }

    char line[128];
    const int sht_ok = diag_probe_addr(hi2c, DIAG_SHT45_ADDR_7BIT);
    const unsigned long sht_err = (unsigned long)HAL_I2C_GetError(hi2c);

    const int sgp_ok = diag_probe_addr(hi2c, DIAG_SGP41_ADDR_7BIT);
    const unsigned long sgp_err = (unsigned long)HAL_I2C_GetError(hi2c);

    snprintf(line, sizeof(line),
             "[I2C1 PA15/PB9] SHT45(0x44): %s (err=0x%02lX) | SGP41(0x59): %s (err=0x%02lX)\r\n",
             sht_ok ? "ACK" : "NACK",
             sht_ok ? 0UL : sht_err,
             sgp_ok ? "ACK" : "NACK",
             sgp_ok ? 0UL : sgp_err);
    diag_uart_print(huart_debug, line);

    if (sht_ok && sgp_ok) {
        return;
    }

    diag_uart_print(huart_debug, "  Scanning 7-bit I2C1 bus (0x03..0x77):");
    int found = 0;
    for (uint8_t addr = 0x03U; addr <= 0x77U; ++addr) {
        if (diag_probe_addr(hi2c, addr)) {
            snprintf(line, sizeof(line), " 0x%02X", addr);
            diag_uart_print(huart_debug, line);
            ++found;
        }
    }
    if (found == 0) {
        diag_uart_print(huart_debug, " none (check 3.3V, GND, PA15 SCL, PB9 SDA)");
    }
    diag_uart_print(huart_debug, "\r\n");
}
