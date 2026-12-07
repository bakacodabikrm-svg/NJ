#ifndef ARC_ROW_H
#define ARC_ROW_H

#include "nav.h"

typedef struct {
    uint32_t stamp;
    float mm, towards, at_forward;
    bool initialized;
} ArcRowFace;

/* Posterior at a front laser exposure. Bias is the closing speed missed by the wheels. */
typedef struct {
    float distance, bias, odom, p00, p01, p11;
    uint32_t stamp, accepted;
    bool initialized;
} FrontWallEstimate;

typedef struct { float integral, correction; } RowWheelLoop;

typedef struct {
    int cruise, accel, decel, jerk, line_gain, line_damping, deadband;
    int yaw_p, yaw_d, speed_p, speed_i, normal_accel, normal_jerk, front_i, flank_band, left_ff;
} RowTune; /* gains in thousandths, speed/position in mm and seconds */
extern RowTune row_tune;
float shuttle_slip_prior(bool travel_left);

typedef struct {
    float speed, forward_trim, gap_mm;
    bool shuttle, align_front;
    float speed_feedback, normal_bias;
    RowWheelLoop tangent_loop, normal_loop;
    FrontWallEstimate wall;
    bool departed_dock, checking_end, restart_issued;
    unsigned clear_frames, suspect_frames;
    uint32_t check_stamp, suspect_since;
    float clear_surface;
    bool travel_left, slip_anchor;
    float front_goal, aisle_middle, slip, anchor_range, anchor_normal, anchor_travel;
    const char *reason;
    float forward_origin, entry_forward;
    float right_accel, trim_accel, forward_rate;
    float filtered_right_mm;
    float fix_speed_mm_s, fix_position, previous_sample_position;
    uint32_t right_stamp, right_fix_ms, search_since_ms, last_weak_ms;
    uint32_t max_fix_gap_ms;
    unsigned bridge_episodes, range_waits;
    bool bridging, range_waiting, right_tracking;
    bool rolling_exit;  /* Set after arc_row_begin for a right-to-reverse turn. */
    unsigned near_frames, outside_frames;
    unsigned far_frames;
    float far_floor, far_position;
    uint32_t far_stamp;
    bool initialized, have_right_fix, searching, flank_hold, front_hold, rear_hold, dock_hold;
    bool entry_trim, flank_slow;
    unsigned front_holds, rear_holds, flank_slows;
    int last_trim_sign;
    unsigned reversals, front_min, front_max, last_right;
    unsigned rear_min, rear_hits;
    int min_forward_cmd, max_forward_cmd, min_forward_feedback, max_forward_feedback;
    uint32_t front_hits, right_hits, rear_assists;
    float wall_slope; /* Retained as zero in the existing telemetry format. */
    float start_right, ridge_start, ridge_last, open_first;
    uint32_t ridge_stamp;
    unsigned ridge_frames, open_frames;
    bool edge_armed, edge_exit, mapped_start;
    ArcRowFace front, rear;
} ArcRow;

void arc_row_open_tick(ArcRow *row,float cruise_limit,float remaining,float line_error,float yaw,float lateral,
                       float forward,float dt,float *cmd_along,float *cmd_forward);
bool arc_row_open_can_stop(const ArcRow *row,float remaining,float speed);
float arc_row_open_stop_mm(const ArcRow *row,float speed);

void arc_row_begin(ArcRow *row, float initial_right_speed, float forward_at_handoff);
/* right and forward are signed field-frame positions at the odometry timestamp.
   Outputs use these same axes. At a rolling exit, true hands the live velocity
   to the next leg. At a stationary dock the caller checks wheel feedback. */
bool arc_row_tick(ArcRow *row, const NavInput *in, const NavRange rays[4],
                  float right, float forward, float measured_right, float measured_fwd,
                  float dt, float *cmd_right, float *cmd_fwd);

#endif
