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
    bool skip_unchanged_velocity; /* keep feedback polling while a submitted speed holds */
    uint32_t period_ms, reply_ms, fresh_ms, command_ms;
    bool x_firmware; /* false: Emm (1 RPM, 65536/rev, 7B F6); true: X (0.1 RPM, 3600/rev, 8B F6) */
    uint16_t x_accel; /* X firmware acceleration in RPM/s */
} BaseConfig;

typedef enum { BASE_OFF, BASE_ENABLE, BASE_CYCLE, BASE_STOPPING, BASE_FAULT } BaseMode;
typedef enum {
    BASE_ERR_NONE, BASE_ERR_REPLY_TIMEOUT, BASE_ERR_COMMAND_AGE,
    BASE_ERR_TX, BASE_ERR_BUILD_SPEED, BASE_ERR_GENERIC_ACK,
    BASE_ERR_REJECTED_ACK, BASE_ERR_DRIVE_FLAGS, BASE_ERR_ODOM_JUMP
} BaseFaultCause;
typedef struct {
    BaseFaultCause cause;
    BaseMode mode;
    uint8_t step, id, opcode;
    uint32_t at_ms, since_ms, limit_ms;
    /* TX frame for submission failure, RX frame for a rejected reply. For a
       timeout, the last ignored matching reply, if any. dlc=0 means absent. */
    mc_frame_t frame;
    float delta_mm, limit_mm; /* Signed wheel displacement and bound for an odometry jump. */
} BaseFaultInfo;
/* First post-fault wheel observations. The timestamps use the F407 clock.
 * A diagnostic speed reply never substitutes for a drive's stop acceptance. */
typedef struct {
    uint8_t next, pending, valid, flags;
    uint32_t sent_ms, flags_ms, speed_ms, voltage_ms;
    int32_t rpm;
    uint16_t mv;
} BaseFaultDrive;
const char *base_fault_name(BaseFaultCause cause);
typedef struct {
    bool submitted, accepted, rejected, flags_valid, saw_zero, confirmed;
    uint8_t query_op, flags;
    uint32_t stop_ms, query_ms, zero_since, speed_ms, flags_ms;
} BaseWheelStop;
typedef struct {
    uint32_t ms, area[2]; /* Positive/negative released wheel order, raw RPM-ms modulo 2^32. */
} BaseOrderSample;
typedef struct {
    BaseConfig c;
    NavConfig nav;
    NavOdom od;
    float lateral_scale,raw_y_mm; /* Only the active calibrated route overrides 1. */
    BaseMode mode;
    uint8_t step, diag_wheel, expect_id, expect_op, pos_mask, speed_mask;
    uint32_t sent_ms, cycle_ms, goal_ms, pos_ms[4], speed_ms[4], sample_ms, od_ms;
    uint32_t sample_interval_ms; /* Time between complete four-wheel position samples. */
    int64_t position[4], snapshot[4], last_position[4];
    float speed_rpm[4];
    int32_t goal[4], batch[4], applied[4]; /* Last four orders released by CAN sync. */
    bool track_start_orders;
    uint32_t applied_ms, order_area[4][2];
    BaseOrderSample position_order[4],snapshot_order[4];
    bool waiting, goal_set, zero_set, od_fresh, fault;
    bool sync_zero; /* keep a requested stop ahead of subsequent motion until its FF */
    bool batch_submitted;
    uint16_t batch_accel;
    BaseWheelStop stop[4];
    uint32_t stop_poll_ms;
    bool stop_polled, stop_confirmed; /* Every wheel verified stationary after its stop request. */
    bool monitor_stopped; /* keep querying wheel speeds while a station owns the stop */
    bool idle_waiting;
    uint8_t idle_wheel, idle_op;
    uint32_t idle_query_ms;
    BaseFaultInfo first_fault; /* Retained through stop polling, cleared by base_init. */
    BaseFaultDrive fault_drive;
    mc_frame_t ignored_reply; /* Only for the currently outstanding request. */
} BaseBus;
/* Return true if an extended DATA frame was submitted to CAN1 in order.
   Reject bus-off/queue overrun. Drive ACKs gate all four F6 frames before FF. */
typedef bool (*BaseSend)(void *context, const mc_frame_t *frame);
BaseConfig base_default_config(void);
float base_pos_per_rev(const BaseBus *b);
bool base_init(BaseBus *b, const BaseConfig *cfg, const NavConfig *nc);
/* Only at marked start, with all four shafts stationary. */
bool base_start(BaseBus *b, float field_yaw_deg);
bool base_command_raw(BaseBus *b, const float speed_field[4], uint32_t now);
void base_stop(BaseBus *b);
/* Optional read-only monitoring for a stationary vehicle. No enable or motion command. */
void base_idle_speed_poll(BaseBus *b,uint32_t now,BaseSend send,void *context);
void base_idle_wheel_poll(BaseBus *b,uint32_t now,BaseSend send,void *context,bool read_idle_flags);
/* Pure observation. Clear the software fault only on an explicit new command. */
bool base_fault_ready(const BaseBus *b, uint32_t now);
void base_poll(BaseBus *b, uint32_t now, BaseSend send, void *context);
bool base_rx(BaseBus *b, const mc_frame_t *f, bool extended, bool remote, uint32_t now);
/* Call each control tick before nav_step, after setting in->now_ms and yaw validity.
   field_yaw_deg = signed gyro yaw relative to the marked starting orientation. */
void base_nav_feedback(BaseBus *b, NavInput *in, float field_yaw_deg);
#endif
