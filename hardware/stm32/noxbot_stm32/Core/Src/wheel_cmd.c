#include "wheel_cmd.h"
#include "motor_driver.h"
#include <math.h>

/* CONFIG */
#define MAX_WHEEL_RAD_S  1.5f   // tune later

static float cmd_left = 0.0f;
static float cmd_right = 0.0f;

void wheel_cmd_init(void)
{
    motor_driver_init();
    motor_enable();
}

void wheel_cmd_set_velocity(float left_rad_s, float right_rad_s)
{
    cmd_left  = left_rad_s;
    cmd_right = right_rad_s;
}

void wheel_cmd_update(void)
{
    float left_norm  = cmd_left  / MAX_WHEEL_RAD_S;
    float right_norm = cmd_right / MAX_WHEEL_RAD_S;

    if (left_norm > 1.0f)  left_norm = 1.0f;
    if (left_norm < -1.0f) left_norm = -1.0f;

    if (right_norm > 1.0f)  right_norm = 1.0f;
    if (right_norm < -1.0f) right_norm = -1.0f;

    motor_set_output(left_norm, right_norm);
}
