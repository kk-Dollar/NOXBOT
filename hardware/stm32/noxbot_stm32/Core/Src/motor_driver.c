#include "motor_driver.h"
#include "main.h"
#include <math.h>

/* PWM timer */
extern TIM_HandleTypeDef htim1;

/* ===== CONFIG ===== */

#define DEADZONE 0.0f // No deadzone, control layer decides

/* ===== INTERNAL STATE ===== */

static uint8_t motors_enabled = 0;

/* ===== HELPERS ===== */

static float clamp(float v, float min, float max) {
  if (v < min)
    return min;
  if (v > max)
    return max;
  return v;
}

static void set_dir(GPIO_TypeDef *p1, uint16_t pin1, GPIO_TypeDef *p2,
                    uint16_t pin2, int dir) {
  if (dir > 0) {
    HAL_GPIO_WritePin(p1, pin1, GPIO_PIN_SET);
    HAL_GPIO_WritePin(p2, pin2, GPIO_PIN_RESET);
  } else if (dir < 0) {
    HAL_GPIO_WritePin(p1, pin1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(p2, pin2, GPIO_PIN_SET);
  } else {
    // COAST mode (safe)
    HAL_GPIO_WritePin(p1, pin1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(p2, pin2, GPIO_PIN_RESET);
  }
}

static void set_pwm(uint32_t channel, float duty) {
  duty = clamp(duty, 0.0f, 1.0f);
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
  __HAL_TIM_SET_COMPARE(&htim1, channel, duty * arr);
}

/* ===== PUBLIC API ===== */

void motor_driver_init(void) {
  motors_enabled = 0;

  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);

  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);

  /* Start PWM on all 4 channels */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
}

void motor_enable(void) {
  motors_enabled = 1;
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
}

void motor_disable(void) {
  motors_enabled = 0;
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);

  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
}

void motor_set_output(float left, float right) {
  if (!motors_enabled) {
    set_pwm(TIM_CHANNEL_1, 0);
    set_pwm(TIM_CHANNEL_2, 0);
    set_pwm(TIM_CHANNEL_3, 0);
    set_pwm(TIM_CHANNEL_4, 0);
    return;
  }

  left = clamp(left, -1.0f, 1.0f);
  right = clamp(right, -1.0f, 1.0f);

  int left_dir = (left > 0) ? 1 : ((left < 0) ? -1 : 0);
  int right_dir = (right > 0) ? 1 : ((right < 0) ? -1 : 0);

  float left_duty = fabsf(left);
  float right_duty = fabsf(right);

  /* TB6612 brake avoidance */
  if (fabsf(left) < 0.02f && right_duty > 0.01f) {
    left_dir = (right_dir > 0) ? -1 : 1;
  }
  if (fabsf(right) < 0.02f && left_duty > 0.01f) {
    right_dir = (left_dir > 0) ? -1 : 1;
  }

  /* LEFT motors - FL=CH3, RL=CH4 */
  set_dir(FL_IN1_GPIO_Port, FL_IN1_Pin, FL_IN2_GPIO_Port, FL_IN2_Pin, left_dir);
  set_dir(RL_IN1_GPIO_Port, RL_IN1_Pin, RL_IN2_GPIO_Port, RL_IN2_Pin, left_dir);
  set_pwm(TIM_CHANNEL_3, left_duty);
  set_pwm(TIM_CHANNEL_4, left_duty);

  /* RIGHT motors - FR=CH2, RR=CH1 */
  set_dir(FR_IN1_GPIO_Port, FR_IN1_Pin, FR_IN2_GPIO_Port, FR_IN2_Pin,
          right_dir);
  set_dir(RR_IN1_GPIO_Port, RR_IN1_Pin, RR_IN2_GPIO_Port, RR_IN2_Pin,
          right_dir);
  set_pwm(TIM_CHANNEL_2, right_duty);
  set_pwm(TIM_CHANNEL_1, right_duty);
}
