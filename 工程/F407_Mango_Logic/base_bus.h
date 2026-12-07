#ifndef MANGO_BASE_BUS_H
#define MANGO_BASE_BUS_H
#include "motor_can.h"
#include "nav.h"

typedef struct {
    uint8_t id[4];        /* same wheel order as nav_mix */
    int8_t sign[4];       /* motor CW => forward +1, CCW => forward -1 */
    uint8_t wire_per_rpm; /* 0 unknown, 1 S_Vel_IS disabled, 10 enabled */
    uint16_t wire_limit;
    uint8_t emm_accel; /* Emm index, acceleration slope must be measured */
    uint32_t period_ms, reply_ms, fresh_ms, command_ms;
} BaseConfig;

typedef enum { BASE_OFF, BASE_ENABLE, BASE_CYCLE, BASE_STOPPING, BASE_FAULT } BaseMode;
typedef struct {
    bool submitted, accepted, query_pending, saw_zero, confirmed;
    uint32_t stop_ms, query_ms, zero_since, speed_ms;
} BaseWheelStop;
typedef struct {
    BaseConfig c;
    NavConfig nav;
    NavOdom od;
    BaseMode mode;
    uint8_t step, diag_wheel, expect_id, expect_op, pos_mask, speed_mask;
    uint32_t sent_ms, cycle_ms, goal_ms, pos_ms[4], speed_ms[4], sample_ms, od_ms;
    int64_t position[4], snapshot[4], last_position[4];
    float speed_rpm[4];
    int32_t goal[4], batch[4];
    bool waiting, goal_set, zero_set, od_fresh, fault;
    bool sync_zero; /* keep a requested stop ahead of subsequent motion until its FF */
    BaseWheelStop stop[4];
    uint32_t stop_poll_ms;
    bool stop_polled, stop_confirmed; /* all four FE ACKs and two fresh zero RPM observations */
} BaseBus;
/* Return true if an extended DATA frame was submitted to CAN1 in order.
   Reject bus-off/queue overrun. Drive ACKs gate all four F6 frames before FF. */
typedef bool (*BaseSend)(void *context, const mc_frame_t *frame);
BaseConfig base_default_config(void);
bool base_init(BaseBus *b, const BaseConfig *cfg, const NavConfig *nc);
/* Only at marked start, with all four shafts stationary. */
bool base_start(BaseBus *b, float field_yaw_deg);
bool base_command(BaseBus *b, const float wheel_rpm[4], uint32_t now);
void base_stop(BaseBus *b);
void base_poll(BaseBus *b, uint32_t now, BaseSend send, void *context);
bool base_rx(BaseBus *b, const mc_frame_t *f, bool extended, bool remote, uint32_t now);
/* Call each control tick before nav_step, after setting in->now_ms and yaw validity.
   field_yaw_deg = signed gyro yaw relative to the marked starting orientation. */
void base_nav_feedback(BaseBus *b, NavInput *in, float field_yaw_deg);
#endif
