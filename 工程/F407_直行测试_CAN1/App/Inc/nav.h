#ifndef MANGO_NAV_H
#define MANGO_NAV_H

#include <stdbool.h>
#include <stdint.h>

enum { NAV_FRONT, NAV_REAR, NAV_LEFT, NAV_RIGHT, NAV_SENSOR_COUNT };
enum { NAV_FL, NAV_FR, NAV_RL, NAV_RR, NAV_WHEEL_COUNT };
enum { NAV_LANES = 7 };
#define NAV_WAYPOINT_TOL_MM 5.f
/* CLEAR requires a validated lower bound on free range; a timeout is UNKNOWN. */
/* NO_RETURN = completed, healthy, scene-qualified no-target observation.
   Blind/saturated/weak or missing data remains UNKNOWN. NO_RETURN has no distance. */
typedef enum { NAV_UNKNOWN, NAV_HIT, NAV_CLEAR, NAV_NO_RETURN } NavRangeKind;
typedef struct {
    float mm;
    uint32_t stamp_ms; /* individual range measurement time, on the same clock as now_ms */
    NavRangeKind kind;
} NavRange;
typedef struct {
    uint32_t now_ms;
    float x_mm, y_mm, yaw_deg, yaw_rate_dps; /* field odometry; yaw zero = along ridges */
    float vx_mm_s, vy_mm_s;                  /* measured in body frame */
    bool odom_ok, yaw_ok;
    NavRange range[NAV_SENSOR_COUNT]; /* mm from sensor window */
    float peak_wheel_mm_s;            /* maximum absolute measured wheel rim speed */
    uint32_t odom_age_ms;             /* now_ms minus timestamp of the last wheel-position group */
    float odom_field_yaw_deg;         /* heading used to integrate that group when age is nonzero */
} NavInput;
typedef struct {
    float field_x, field_y, lane_width, lane_pitch, headland, short_headland;
    float park_depth, body_length, body_width, wheel_diameter, k_mm;
    float sensor_offset[NAV_SENSOR_COUNT]; /* distance of each window from body centre */
    float cruise, shift_speed, accel, brake, margin, delay_s, max_rpm;
    uint32_t range_age_ms;
    float open_range_mm, open_speed; /* surveyed reliable range; zero speed disables mapped crawl */
} NavConfig;
typedef enum {
    NAV_IDLE,
    NAV_ENTER,
    NAV_ROW,
    NAV_SHIFT,
    NAV_RETURN_SIDE,
    NAV_RETURN_ROW,
    NAV_EXIT,
    NAV_DONE
} NavPhase;
enum { NAV_POSE_SAMPLES = 12 };
typedef struct {
    uint32_t stamp_ms;
    float x, y, yaw;
} NavPoseSample;
typedef struct {
    NavPhase phase;
    int lane, dir;
    bool picking, clock_set, opening_seen;
    int observed_ridge; /* index of the last measured ridge end, -1 once consumed */
    float pick_x, pick_y_offset, cmd_x, cmd_y, target_yaw, ox, oy;
    uint32_t last_ms;
    NavPoseSample poses[NAV_POSE_SAMPLES]; /* recent wheel samples for aligning delayed ranges */
    uint8_t pose_next, pose_count;
} Nav;
typedef struct {
    NavPhase phase;
    int lane, dir;
    bool pick_ready, stopped, blocked;
    float x_mm, y_mm;                  /* wall-corrected field coordinates */
    float vx_mm_s, vy_mm_s, omega_dps; /* commanded in body frame */
    float rpm[NAV_WHEEL_COUNT];        /* signed, forward-positive: FL FR RL RR */
} NavOutput;
typedef struct {
    float x_mm, y_mm, previous_yaw;
} NavOdom;

NavConfig nav_default_config(void);
bool nav_config_ok(const NavConfig *c);
void nav_init(Nav *n);
/* Place in parking bay with vehicle pointing along field +x (parallel to ridges).
   yaw_deg is the raw gyro reading at that orientation; supply raw readings thereafter. */
bool nav_start(Nav *n, const NavConfig *c, float yaw_deg);
bool nav_pick_at(Nav *n, const NavConfig *c, float field_x_mm);
/* Signed field +Y displacement from the lane centre. Includes a 15 mm reserve
   beyond the configured margin for real aperture/footprint variation. */
float nav_pick_offset_limit(const NavConfig *c);
bool nav_pick_pose(Nav *n, const NavConfig *c, float field_x_mm, float y_offset_mm);
void nav_pick_done(Nav *n);
bool nav_is_stopped(const NavInput *in);
void nav_step(Nav *n, const NavConfig *c, const NavInput *in, bool hold, bool arms_clear,
              NavOutput *out);
void nav_odom_start(NavOdom *od, const NavConfig *c, float field_yaw_deg);
void nav_odometry_step(NavOdom *od, const float wheel_delta_mm[4], float field_yaw_deg);
float nav_scaled_odometry_step(NavOdom *od,const float wheel_delta_mm[4],float field_yaw_deg,float lateral_scale);
void nav_mix(const NavConfig *c, float vx, float vy, float omega_dps, float rpm[4]);
#endif
