#ifndef ROBOT_MICROROS_H
#define ROBOT_MICROROS_H

#include <stdint.h>

void Robot_MicroRosTask(void const *argument);
void Robot_RosCmdVel_Set(float linear_x_m_s, float angular_z_rad_s);
void Robot_RosCmdVel_Clear(void);

extern volatile uint8_t g_microros_connected;
extern volatile uint8_t g_microros_time_synced;
extern volatile uint32_t g_microros_odom_pub_count;
extern volatile uint32_t g_microros_cmd_vel_rx_count;

#endif
