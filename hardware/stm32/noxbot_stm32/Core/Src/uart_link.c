#include "uart_link.h"
#include "main.h"
#include <string.h>

/* CubeMX-generated UART handle */
extern UART_HandleTypeDef huart2;

/* ================= PROTOCOL =================
 *
 * ESP32 → STM32  (8 bytes)
 * [float left_rad_s][float right_rad_s]
 *
 * STM32 → ESP32 (16 bytes)
 * [float posL][float velL][float posR][float velR]
 *
 * ============================================ */

/* RX buffer for wheel commands */
static uint8_t rx_buf[8];

/* ================= PUBLIC API ================= */

HAL_StatusTypeDef UART_Link_Init(void)
{
    /* Nothing required now.
     * Future:
     *  - DMA
     *  - Framing / CRC
     */
    return HAL_OK;
}

/* ---------- STM32 → ESP32 ---------- */
HAL_StatusTypeDef UART_Link_SendEncoder(float p1, float v1,
                                        float p2, float v2)
{
    uint8_t tx_buf[16];

    memcpy(&tx_buf[0],  &p1, 4);
    memcpy(&tx_buf[4],  &v1, 4);
    memcpy(&tx_buf[8],  &p2, 4);
    memcpy(&tx_buf[12], &v2, 4);

    return HAL_UART_Transmit(&huart2, tx_buf, sizeof(tx_buf), 10);
}

/* ---------- ESP32 → STM32 ---------- */
HAL_StatusTypeDef UART_Link_ReadWheelCmd(float *left, float *right)
{
    if (!left || !right)
        return HAL_ERROR;

    /* Non-blocking read:
     * - timeout = 1 ms
     * - returns HAL_TIMEOUT if no complete frame available
     */
    HAL_StatusTypeDef status = HAL_UART_Receive(&huart2, rx_buf, sizeof(rx_buf), 1);
    
    if (status != HAL_OK)
        return status;

    memcpy(left,  &rx_buf[0], 4);
    memcpy(right, &rx_buf[4], 4);

    return HAL_OK;
}
