#ifndef AS5600_H
#define AS5600_H

#include "stm32f4xx_hal.h"

/* Public API */
HAL_StatusTypeDef AS5600_Init(void);

/*
 * Read position and velocity
 * position: raw encoder counts (0–4095)
 * velocity: counts per second (signed)
 */
HAL_StatusTypeDef AS5600_ReadPosVel(float *pos1, float *vel1,
                                    float *pos2, float *vel2);

#endif
