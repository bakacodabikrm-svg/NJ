#ifndef STRAIGHT_APP_H
#define STRAIGHT_APP_H
#include "motor_can.h"
void app_init(void);
void app_tick(uint32_t now, bool k0_pressed, bool k1_pressed);
void app_imu_byte(uint8_t byte, uint32_t received_ms);
void app_console_byte(uint8_t byte, uint32_t now);
#ifdef COURSE_X5_ETH
void app_course_tick(uint32_t now, uint8_t key_mask);
void app_can_poll(uint32_t now);
void app_x5_eth_poll(uint32_t now);
#endif
void app_can_rx(const mc_frame_t *f, uint32_t now);
#endif
