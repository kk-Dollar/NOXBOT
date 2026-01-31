#include "control.h"
#include "as5600.h"
#include "motor_driver.h"
#include "pid.h"
#include "stm32f4xx_hal.h"
#include "uart_link.h"
#include <math.h>

/* ================= CONFIG ================= */

#define CONTROL_DT 0.01f          // 10 ms (TIM3 @ 100 Hz)
#define CMD_TIMEOUT_MS 2000       // Stop motors if no cmd in 2 sec
#define MAX_WHEEL_VEL 15.0f       // rad/s
#define MAX_ACCEL 40.0f           // rad/s^2 command ramp
#define VEL_LPF_ALPHA 0.2f        // velocity low-pass filter
#define VEL_NOISE_THRESHOLD 0.3f  // rad/s - velocities below this are noise
#define POS_NOISE_THRESHOLD 0.01f // rad - position changes below this are noise

/* ================= INTERNAL STATE ================= */

static PID_t pid_left;
static PID_t pid_right;

static float target_left = 0.0f;
static float target_right = 0.0f;

static float cmd_l_ramped = 0.0f;
static float cmd_r_ramped = 0.0f;

static float vel_l_f = 0.0f;
static float vel_r_f = 0.0f;

static uint32_t last_cmd_ms = 0;
static uint8_t motors_armed = 0;

static float last_pos_l_sent = 0.0f;
static float last_pos_r_sent = 0.0f;

/* ================= UTILS ================= */

static float clamp(float v, float min, float max) {
  if (v < min)
    return min;
  if (v > max)
    return max;
  return v;
}

static float ramp(float current, float target, float dt) {
  float diff = target - current;
  float max_step = MAX_ACCEL * dt;

  if (diff > max_step)
    diff = max_step;
  if (diff < -max_step)
    diff = -max_step;

  return current + diff;
}

/* ================= PUBLIC API ================= */

void control_init(void) {
  /* Velocity PID - REDUCED GAINS for stability */
  PID_Init(&pid_left, 0.05f, 0.01f, 0.0f, -1.0f, 1.0f);
  PID_Init(&pid_right, 0.05f, 0.01f, 0.0f, -1.0f, 1.0f);

  motor_disable();

  target_left = 0.0f;
  target_right = 0.0f;
  cmd_l_ramped = 0.0f;
  cmd_r_ramped = 0.0f;
  vel_l_f = 0.0f;
  vel_r_f = 0.0f;

  last_cmd_ms = HAL_GetTick();
  motors_armed = 0;
}

void control_set_target(float left, float right) {
  float new_left = clamp(left, -MAX_WHEEL_VEL, MAX_WHEEL_VEL);
  float new_right = clamp(right, -MAX_WHEEL_VEL, MAX_WHEEL_VEL);

  /* Reset integrators only when command changes significantly */
  if (fabsf(new_left - target_left) > 0.5f)
    PID_Reset(&pid_left);
  if (fabsf(new_right - target_right) > 0.5f)
    PID_Reset(&pid_right);

  target_left = new_left;
  target_right = new_right;
  last_cmd_ms = HAL_GetTick();
  motors_armed = 1;
}

/* ================= CONTROL LOOP ================= */

void control_update(void) {
  float pos_l, vel_l, pos_r, vel_r;

  if (AS5600_ReadPosVel(&pos_l, &vel_l, &pos_r, &vel_r) != HAL_OK)
    return;

  /* ---------- NOISE FILTER ---------- */
  /* TEMPORARILY DISABLED for debugging */
  // if (fabsf(vel_l) < VEL_NOISE_THRESHOLD)
  //     vel_l = 0.0f;
  // if (fabsf(vel_r) < VEL_NOISE_THRESHOLD)
  //     vel_r = 0.0f;

  /* Position deadband - only update if changed significantly */
  if (fabsf(pos_l - last_pos_l_sent) > POS_NOISE_THRESHOLD)
    last_pos_l_sent = pos_l;
  else
    pos_l = last_pos_l_sent;

  if (fabsf(pos_r - last_pos_r_sent) > POS_NOISE_THRESHOLD)
    last_pos_r_sent = pos_r;
  else
    pos_r = last_pos_r_sent;

  /* ---------- SEND FEEDBACK TO ESP32 ---------- */
  UART_Link_SendEncoder(pos_l, vel_l, pos_r, vel_r);

  /* ---------- WATCHDOG ---------- */
  if ((HAL_GetTick() - last_cmd_ms) > CMD_TIMEOUT_MS) {
    target_left = 0.0f;
    target_right = 0.0f;
    cmd_l_ramped = 0.0f;
    cmd_r_ramped = 0.0f;
    motors_armed = 0;
    motor_disable();
    return;
  }

  if (!motors_armed)
    return;

  motor_enable();

  /* ---------- COMMAND RAMP ---------- */
  cmd_l_ramped = ramp(cmd_l_ramped, target_left, CONTROL_DT);
  cmd_r_ramped = ramp(cmd_r_ramped, target_right, CONTROL_DT);

  /* ---------- VELOCITY FILTER ---------- */

  vel_l_f += VEL_LPF_ALPHA * (vel_l - vel_l_f);
  vel_r_f += VEL_LPF_ALPHA * (vel_r - vel_r_f);

  /* ---------- PID ---------- */
  float out_l = PID_Update(&pid_left, cmd_l_ramped, vel_l_f, CONTROL_DT);
  float out_r = PID_Update(&pid_right, cmd_r_ramped, vel_r_f, CONTROL_DT);

  if (fabsf(cmd_l_ramped) < 0.05f)
    out_l = 0.0f;

  if (fabsf(cmd_r_ramped) < 0.05f)
    out_r = 0.0f;

  motor_set_output(out_l, out_r);
}

/* ================= TIMER CALLBACK ================= */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM3) {
    control_update(); // hard real-time loop
  }
}
