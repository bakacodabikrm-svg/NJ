#ifndef COURSE_ROW_PATROL_H
#define COURSE_ROW_PATROL_H
#include "row_wire.h"
#include "nav.h"

enum { ROW_LENGTH_MM=2200, ROW_SCOUT_MM_S=150, ROW_RIDGE_CRUISE_MM_S=260, ROW_CLEAR_CRUISE_MM_S=650 };
enum { ROW_PATROL_CLEAR_MM_S=320, ROW_PATROL_LIMIT_RISE_MM_S2=180 };
enum { ROW_MANUAL_JOG_LAUNCH_MS=750, ROW_MANUAL_JOG_LAUNCH_MM_S=150 };
typedef struct {
    RowPhase phase;
    int direction;
    uint32_t run_id, target_id, station_since, since, wall_sample;
    uint32_t observation_ms, clear_ms, pair_ms, ridge_wait_since;
    bool vision_ready, stow_requested, have_line, pose_valid, resting, open_field;
    bool approach_observed, confirmed_clear, fast_profile, jog_cold_start, jog_rolling_profile;
    bool jog_follow_hold, jog_adaptive, jog_yaw_crawl, jog_heading_room, jog_recenter;
    bool jog_manual_launch, center_hold;
    bool auto_pick_jog, rolling_pick, yaw_recover;
    float s, velocity, command, line_x, wall_s, pair_s, wall_width, usable_half_gap, ridge_limit;
    float lean_offset_mm, lean_target_mm;
    int recenter_dir;
    float recenter_angle, recenter_target, recenter_fraction, recenter_near_mm;
    float gap_history[2][3];
    uint32_t gap_stamp[2], gap_update_ms;
    unsigned gap_count,gap_index;
    int gap_votes;
    bool recenter_blocked;
    float jog_start_s, jog_cruise_rise_s, jog_recover_s, jog_center_release, jog_peak_vel;
    float jog_speed_limit_mm_s, scout_speed_ceiling;
    uint32_t jog_yaw_recovery_ms;
    float slip_ratio, slip_origin_x, slip_origin_s;
    float slip_displacement_mm, slip_covered_mm;
    unsigned slip_sample_count;
    float rear_extension_mm, rear_reserve_mm;
    float face_distance[2], closing_mm_s[2], forward_bias_scale;
    uint32_t face_stamp[2], rate_stamp;
    bool slip_origin_valid, face_sample_valid, optical_rate_valid, drift_origin_valid;
    float drift_slip, drift_origin_x, drift_origin_s, drift_prev_obs;
    unsigned drift_samples;
    int stop_mm, route_mm;
    int approach_stop_mm;
    uint32_t fine_since;
    float fine_origin, fine_base, fine_speed;
    unsigned fine_count;
    bool fine_braking;
} RowPatrol;

void row_patrol_init(RowPatrol *r,int direction,uint32_t now);
bool row_patrol_plan(RowPatrol *r,uint32_t id,int stop_mm);
void row_patrol_resume(RowPatrol *r,uint32_t now);
/* Called with field coordinates relative to departure, heading fixed at zero.
 * Front and rear ranging windows face the two ridges during a lateral pass. */
bool row_patrol_track_ridges(RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                             uint32_t now,float yaw_cos,float x);
void row_patrol_observe_drift(RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                              uint32_t now,float yaw_cos,float x);
bool row_ridge_can_stop(float remaining,float speed);
float row_ridge_stop_mm(float speed);
float row_ridge_scout_ceiling(RowPatrol *r,float requested,float dt);
float row_heading_speed(RowPatrol *r,float remaining,float yaw,float speed_limit,float dt);
float row_approach_speed(RowPatrol *r,float remaining,float yaw,float speed_limit,float dt);
float row_ridge_speed(RowPatrol *r,float remaining,float line_error,float yaw,
                      float projected_half_width,float speed_limit,float dt);
float row_jog_speed(RowPatrol *r,float remaining,float yaw,float edge,float dt);
float row_heading_jog_speed(RowPatrol *r,float remaining,float yaw,float lead_mm_s,float dt);
typedef struct { float center_mm,avoid_mm; } RowNormalCorrection;
float row_ridge_clearance(RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                          uint32_t now,float line_error,float yaw,float yaw_rate,
                          float normal_mm_s,float normal_accel,RowNormalCorrection *normal);
bool row_ridge_body_clear(const RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                          uint32_t now,float yaw);
bool row_ridge_recenter(RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                        uint32_t now,float yaw,float rate,float dt);
float row_lateral_2200_speed(RowPatrol *r,float remaining,float yaw,float clearance_factor,bool following,float dt);
#endif
