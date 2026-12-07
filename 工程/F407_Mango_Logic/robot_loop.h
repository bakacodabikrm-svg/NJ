#ifndef MANGO_ROBOT_LOOP_H
#define MANGO_ROBOT_LOOP_H
#include "base_bus.h"
#include "mission.h"
#include "pc_pick.h"
#include "wit_imu.h"

typedef struct {
    void *context;
    BaseSend can1; /* ordered extended DATA frame submission; see base_bus.h */
    /* True = copied into the CAN2 adapter queue. That adapter independently
       reports *drive* acceptance in feedback.axis[axis].accepted_serial. */
    bool (*upper_command)(void *, unsigned side, unsigned axis, const arm_command_t *);
    bool (*x5_uart)(void *, const uint8_t *, unsigned length);
} RobotIo;
typedef struct {
    Mission mission;
    BaseBus base;
    wit_imu_t imu;
    VisionParser wire;
    PcPickReceiver pc_picks;
    NavInput sensed;
    uint32_t imu_age_ms, upper_sent[ARM_SIDES][ARM_AXES], halt_retry_ms;
    int yaw_sign; /* bench check: positive = counterclockwise viewed from above */
    bool x_confirmed[ARM_SIDES], started, halted, upper_stop_confirmed;
} Robot;
bool robot_init(Robot *r, const MissionConfig *mission, const BaseConfig *base, int yaw_sign,
                uint32_t imu_max_ms);
/* In preparation physically align each X slide to the retracted datum,
   immobilize it there, then confirm. No motor frame is sent before start. */
bool robot_confirm_x(Robot *r, unsigned side, bool physically_at_mark);
bool robot_start(Robot *r, uint32_t now);
void robot_stop(Robot *r, uint32_t now);
/* Foreground dispatch; ISR/DMA should queue bytes/frames with arrival stamps.
   Use one execution context for the API so callbacks cannot race a state update. */
void robot_imu_byte(Robot *r, uint8_t byte, uint32_t rx_ms);
bool robot_x5_byte(Robot *r, uint8_t byte, uint32_t rx_ms);
bool robot_pc_pick_line(Robot *r,const char *line,uint32_t now,void *uart,PcPickWrite write);
bool robot_can1_rx(Robot *r, const mc_frame_t *frame, bool extended, bool remote, uint32_t rx_ms);
/* Run this frequently (e.g. every 0.5-1 ms and after RX), independent of nav tick. */
void robot_can1_poll(Robot *r, uint32_t now, const RobotIo *io);
/* 100 Hz is the starting schedule for the mission, not a sensor sampling rate. */
void robot_tick(Robot *r, uint32_t now, const NavRange range[NAV_SENSOR_COUNT],
                const arm_fb_t upper[ARM_SIDES], const RobotIo *io);
#endif
