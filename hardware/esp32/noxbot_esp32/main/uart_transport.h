#pragma once
#include <stdbool.h>
#include <stdint.h>

void uart_transport_init(void);

/* STM32 → ESP32 */
bool uart_get_feedback(float *pl, float *vl,
                       float *pr, float *vr,
                       int64_t *age_ms);

/* ESP32 → STM32 */
void uart_send_wheel_cmd(float left_rad_s, float right_rad_s);
bool uart_wait_ready(uint32_t timeout_ms);
