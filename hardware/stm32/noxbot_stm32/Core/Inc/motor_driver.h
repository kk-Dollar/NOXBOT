#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include "stm32f4xx_hal.h"

/* ===== API ===== */

void motor_driver_init(void);

void motor_enable(void);
void motor_disable(void);

/*
 * left, right ∈ [-1.0 … +1.0]
 * sign → direction
 * magnitude → PWM duty
 */
void motor_set_output(float left, float right);

#endif
