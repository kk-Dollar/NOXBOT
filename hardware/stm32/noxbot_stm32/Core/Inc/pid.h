#ifndef PID_H
#define PID_H

typedef struct
{
    float kp;
    float ki;
    float kd;

    float prev_error;
    float integral;

    float out_min;
    float out_max;
} PID_t;

void PID_Init(PID_t *pid,
              float kp, float ki, float kd,
              float out_min, float out_max);

float PID_Update(PID_t *pid,
                 float target,
                 float measured,
                 float dt);

/* 🔥 ADD THIS */
void PID_Reset(PID_t *pid);

#endif
