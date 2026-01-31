#ifndef WHEEL_CMD_H
#define WHEEL_CMD_H

void wheel_cmd_init(void);
void wheel_cmd_set_velocity(float left_rad_s, float right_rad_s);
void wheel_cmd_update(void);

#endif
