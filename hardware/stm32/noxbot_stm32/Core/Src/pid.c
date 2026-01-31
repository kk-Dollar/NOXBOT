#include "pid.h"

static float clamp(float v, float min, float max) {
  if (v < min)
    return min;
  if (v > max)
    return max;
  return v;
}

void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min,
              float out_max) {
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;

  pid->prev_error = 0.0f;
  pid->integral = 0.0f;

  pid->out_min = out_min;
  pid->out_max = out_max;
}

float PID_Update(PID_t *pid, float target, float measured, float dt) {
  float error = target - measured;

  pid->integral += error * dt;
  float derivative = (error - pid->prev_error) / dt;

  float out = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;

  pid->prev_error = error;

  return clamp(out, pid->out_min, pid->out_max);
}

/* 🔥 THIS FIXES YOUR BUILD */
void PID_Reset(PID_t *pid) {
  pid->prev_error = 0.0f;
  pid->integral = 0.0f;
}
