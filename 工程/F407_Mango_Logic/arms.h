#ifndef MANGO_ARMS_H
#define MANGO_ARMS_H
#include <stdbool.h>
#include <stdint.h>

enum { ARM_LEFT=0, ARM_RIGHT=1, ARM_SIDES=2 };
enum { ARM_X=0, ARM_Z=1, ARM_CLAW=2, ARM_AXES=3 };
typedef enum {
    ARM_UNREFERENCED, ARM_ZERO_X, ARM_NEEDS_Z, ARM_HOME_RELEASE, ARM_HOME_SEEK,
    ARM_HOME_BRAKE, ARM_ZERO_Z, ARM_STOW, ARM_READY, ARM_PREALIGN, ARM_RECHECK, ARM_APPROACH,
    ARM_AT_FRUIT, ARM_GRIP, ARM_PULL, ARM_RETRACT, ARM_TO_BIN, ARM_DROP,
    ARM_UNPULL, ARM_OPEN_AT_TREE, ARM_RELEASE_CHECK, ARM_ABORT_RETRACT, ARM_FINISH_PULL, ARM_FAULT
} arm_state_t;
typedef enum {
    ARM_HOLD, ARM_POSITION_MM, ARM_VELOCITY_MM_S, ARM_SET_ORIGIN,
    ARM_OPEN, ARM_CLOSE
} arm_op_t;
/* X firmware direction byte on both physical claws (ID5 and ID6). */
typedef enum { ARM_JAW_CW=0, ARM_JAW_CCW=1, ARM_JAW_NO_TURN=2 } arm_jaw_direction_t;
/* Send once for a NEW serial, with a bounded drive-side command/feedback timeout.
 * HOLD stops current motion and retains load. SET_ORIGIN redefines the present
 * station as zero. OPEN/CLOSE use the mechanically calibrated claw profile.
 * CLOSE must be force/displacement limited by the drive or the mechanism.
 * Position, velocity, homing ramps and jaw calibration belong to CAN2 adapter. */
typedef struct {
    arm_op_t op; float value; uint32_t serial; uint8_t can_id;
    uint8_t fruit_mark; /* Z position: 1/2 select the taught drive target, 0 uses ordinary travel. */
    uint16_t top_cw_deg; /* Absolute CW offset from this lift's top for a marked position. */
    arm_jaw_direction_t jaw_direction; /* Valid for OPEN/CLOSE, NO_TURN otherwise. */
} arm_command_t;
typedef struct {
    bool online, stopped;
    float position_mm;          /* X/Z measured in the calibrated axis frame */
    uint32_t received_ms, accepted_serial;
} arm_axis_fb_t;
typedef struct {
    arm_axis_fb_t axis[ARM_AXES];
    bool z_lower, z_upper;      /* debounced switch inputs */
    bool claw_is_open;         /* measured open position or switch */
} arm_fb_t;
typedef struct {
    float x_max, z_max, z_standby, x_bin, z_bin;
    float x_clear;             /* loaded gripper INSIDE calibrated travel envelope at x<=x_clear */
    float pull_mm, home_speed_mm_s, tolerance_mm;
} arm_geometry_t;
typedef struct {
    arm_geometry_t side[ARM_SIDES];
    uint32_t motion_timeout_ms, observation_timeout_ms, feedback_ttl_ms;
    uint32_t vision_ttl_ms, still_dwell_ms;
    bool swap_arm_groups; /* swap camera-side assignments while retaining each physical axis group */
} arms_config_t;
typedef enum {
    ARM_EV_TARGET, ARM_EV_GRIPPED, ARM_EV_DETACHED, ARM_EV_FAILED,
    ARM_EV_ATTACHED, ARM_EV_RELEASED, ARM_EV_UNCERTAIN, ARM_EV_TARGET_AT_BOTTOM, ARM_EV_IN_JAW
} arm_event_t;
typedef enum {
    ARM_ERR_NONE, ARM_ERR_TIMEOUT, ARM_ERR_FEEDBACK, ARM_ERR_LIMIT,
    ARM_ERR_BASE_MOVING, ARM_ERR_VISION, ARM_ERR_ABORT
} arm_error_t;
typedef struct {
    arm_state_t state; arm_error_t error;
    arm_command_t cmd[ARM_AXES];
    uint32_t entered_ms, job, completed_job, skipped_job, next_serial, observation_ms;
    uint32_t claw_still_since,pull_still_since,attached_since,attached_latest;
    float target_x, target_z, home_progress_z;
    uint32_t home_progress_ms;
    bool return_at_bottom, fruit_in_jaw;
    bool cleared, grip_observed, detached_observed, claw_still;
    bool pull_still,attached_seen,release_observed;
} arm_side_t;
typedef struct {
    arms_config_t config;
    arm_side_t side[ARM_SIDES];
    uint32_t still_since;
    bool base_still;
} arms_t;

bool arms_init(arms_t *a,const arms_config_t *config);
/* Local board button: first physically align the individual X slide with its
 * retracted datum (manual/supervised jog), stop it and explicitly confirm. */
bool arms_mark_x(arms_t *a,unsigned side,bool operator_verified,bool base_still,
                 const arm_fb_t *fb,uint32_t now);
bool arms_home_z(arms_t *a,unsigned side,bool base_still,const arm_fb_t *fb,uint32_t now);
/* Optional advance height with both axes referenced, X stowed. No grip or extension. */
bool arms_preheight(arms_t *a,unsigned side,float z_mm,uint32_t now);
bool arms_start(arms_t *a,unsigned side,uint32_t job,float x_mm,float z_mm,uint32_t now);
/* A local observation/converted exposure stamp in F407 monotonic milliseconds;
 * for TARGET, stamp must be AFTER stop dwell and arrival in RECHECK. For GRIPPED
 * and DETACHED use observations captured after that action began. */
bool arms_event(arms_t *a,unsigned side,uint32_t job,arm_event_t kind,
                float x_mm,float z_mm,uint32_t observed_ms,uint32_t now);
bool arms_approach(arms_t *a,unsigned side,uint32_t job,unsigned fruit_mark,bool bottom_only,
                   float x_mm,float z_mm,uint32_t observed_ms,uint32_t now);
void arms_step(arms_t *a,uint32_t now,bool base_still,const arm_fb_t fb[ARM_SIDES]);
bool arms_clear_to_drive(const arms_t *a);
bool arms_needs_stop(const arms_t *a);
void arms_abort(arms_t *a,uint32_t now);
/* Only after human unloads/resolves the fault; re-establish both axis references. */
bool arms_recover(arms_t *a,unsigned side,bool operator_verified,bool base_still,uint32_t now);

/* X/Z transport boundary. Counts are relative to the accepted home reference;
 * direction=+1 or -1, mechanics expressed in LEAD (travel per screw revolution). */
typedef struct {
    float lead_mm, motor_turns_per_screw_turn;
    uint32_t command_steps_per_motor_turn, encoder_counts_per_motor_turn;
    int direction;
} arm_screw_t;
bool arms_mm_to_steps(const arm_screw_t *drive,float mm,int32_t *signed_steps);
bool arms_counts_to_mm(const arm_screw_t *drive,int64_t counts_from_home,float *mm);
bool arms_mm_s_to_rpm(const arm_screw_t *drive,float mm_s,float *signed_rpm);
#endif
