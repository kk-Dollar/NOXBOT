#ifndef UART_LINK_H
#define UART_LINK_H

#include "stm32f4xx_hal.h"

/* Public API */
HAL_StatusTypeDef UART_Link_Init(void);

/*
 * Send encoder position and velocity
 * p = position (counts)
 * v = velocity (counts/sec)
 */
HAL_StatusTypeDef UART_Link_SendEncoder(float p1, float v1,
                                        float p2, float v2);

/*
 * Read wheel velocity commands from ESP32
 * left, right = velocity in rad/s
 */
HAL_StatusTypeDef UART_Link_ReadWheelCmd(float *left, float *right);

#endif
