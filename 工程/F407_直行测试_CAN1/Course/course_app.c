#include "arc_entry.h"
#include "course_pick.h"
#include "x5_station.h"
#include "row_patrol.h"
#include "upper_pick.h"
#include "pick_eth_net.h"
#include "pick_eth_mac.h"
#include "app.h"
#include "base_bus.h"
#include "platform.h"
#include "rows_laser.h"
#include "wit_imu.h"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Diagram coordinates, mm from the inside lower-left corner, +x right,
   +y into the field. Chassis nose stays along +y throughout the course. */
typedef enum { BAY, ENTRY, ROW, SHIFT, PARK } Kind;
typedef struct { int x, y; Kind kind; unsigned lane; } Waypoint;
static const Waypoint path[] = {
    {200,-500,BAY,0}, {200,3700,ENTRY,6}, {2800,3700,ROW,6},
    {2800,3000,SHIFT,5}, {200,3000,ROW,5},
    {200,2300,SHIFT,4}, {2800,2300,ROW,4},
    {2800,1600,SHIFT,3}, {200,1600,ROW,3},
    {200,900,SHIFT,2}, {2800,900,ROW,2},
    {2800,200,SHIFT,1}, {200,200,ROW,1}, {200,-500,PARK,0}
};
enum { N_POINTS=sizeof path/sizeof *path, FRESH_MS=200, PERIOD_MS=10 };
enum { BASE_CAN_PERIOD_MS=20, ROW_SCOUT_CAN_PERIOD_MS=10, ROW_APPROACH_PERIOD_MS=5 };
enum { BASE_EMM_ACCEL_CRUISE=140, BASE_EMM_ACCEL_LAUNCH=210, BASE_EMM_ACCEL_RECOVERY=140 };
enum { BASE_X_ACCEL_CRUISE=260, BASE_X_ACCEL_LAUNCH=100, BASE_X_ACCEL_RECOVERY=140, BASE_X_ACCEL_BRAKE=680 };
enum {
    X_TUNE_MAX_MA=5000, X_TUNE_STALL_GUARD=0, X_TUNE_STALL_RPM=4, X_TUNE_STALL_MA=4500, X_TUNE_STALL_MS=5000,
    /* Mass-matched (~23 kg rear-heavy) X42S speed-loop gains & stiffness:
       suppress light front breakaway overshoot while boosting heavy rear torque. */
    X_TUNE_VKP=13500, X_TUNE_VKI=32, X_TUNE_STIFF=1440
};
enum { ENTRY_CRUISE_MM_S=550, ENTRY_MAP_TOL_MM=350 }; /* Half a lane pitch. */
#define ENTRY_REV "CH0v4"
#define ROUTE_REV "SHUTTLE75R31.66-RIDGES"
enum { STRAIGHT_CRUISE=550, STRAIGHT_ACCEL=700, STRAIGHT_DECEL=800, FRONT_STOP=75 };
enum { ENTRY_FORWARD_CRUISE=1100, THREE_LEG_CRUISE=1200, REVERSE_MM=700, RIGHT_CLEARANCE=65 };
enum {
    STRAIGHT_LASERS=(1u<<NAV_FRONT)|(1u<<NAV_LEFT),
    ROW_LASERS=(1u<<NAV_FRONT)|(1u<<NAV_REAR)|(1u<<NAV_RIGHT),
    ALL_LASERS=(1u<<NAV_SENSOR_COUNT)-1u
};
typedef enum { ARC_FIRST, STRAIGHT_ONLY, FULL_COURSE, TEST_ENTRY, RIGHT_ONLY, SHUTTLE, ROW220, BASE_JOG } CourseRoute;
enum { JOG_MIN_MM=20, JOG_SHORT_MM=1000, JOG_DEFAULT_MM=100 };
enum { JOG_SPEED_MIN_MM_S=80, JOG_SPEED_MAX_MM_S=650 };
enum { ADAPTIVE_TRAIN_DISTANCE_MM=3000, ADAPTIVE_TRAIN_SPEED_MAX_MM_S=550 };
enum { ROW220_RIDGE_WAIT_MS=20000, ROW220_END_HOLD_MS=2000 };
static CourseRoute mission;
static ArcRoute arc;
typedef struct {
    unsigned ticks, slow, yaw_peak;
    unsigned front_samples,front_error_sum;
    unsigned pairs,balance_sum,yaw_samples,dv_count;
    uint32_t front_stamp,rear_stamp,wheel_stamp;
    float yaw_sum2,dv_sum2,previous_v;
    float sum_v, sum_v2, sum_f2, cross_peak;
    float wall_reference, wall_sum2, wall_peak;
    unsigned wall_samples;
    unsigned pauses;
    bool rolling, pending_pause;
    bool cruising, moving;
} LegStats;
typedef struct {
    unsigned seq, ms, mean, jitter, normal, yaw, cross, lows, turns, holds;
    int dir, wall, end_front, front_mae;
    unsigned yaw_rms,body_samples,rough,pairs,balance,stop_wheel;
    unsigned line_rms,line_peak,line_frames;
    unsigned pauses;
    int end_yaw;
} TrialResult;
static struct {
    unsigned leg;
    int dir, dest_mm;
    uint32_t started_ms, lease_ms, align_ms, front_stamp;
    unsigned front_hits;
    float start_x, start_y, vel, fwd, sent;
    float bias[2];
    uint32_t heading_stamp;
    unsigned heading_hits;
    bool heading_pending;
    LegStats stats;
    bool series, waiting, released, manual, resume_align, partial;
    unsigned pair_limit;
    TrialResult latest[40];
} trial;
static int trial_reference_cdeg=36000;
static struct { unsigned done,pairs; int ref; bool saved,request; } manual;
static void save_manual(void) {
    uint32_t word=(0x15u<<27)|(manual.done<<21)|(manual.pairs<<16)|(uint16_t)manual.ref;
    manual.saved=platform_progress_save(word);
}
static void report_manual(void) {
    char msg[132];
    snprintf(msg,sizeof msg,"PROGRESS done=%u/%u pairs=%u next=%s ref=%d saved=%u mode=%s\r\n",
        manual.done,2u*manual.pairs,manual.done/2u,manual.done==2u*manual.pairs && manual.pairs ? "DONE" :
        manual.done%2u ? "LEFT" : "RIGHT",manual.ref,(unsigned)manual.saved,
        trial.manual ? "KEY" : "STANDBY");
    platform_uart_write(msg);
}
/* All coordinates and commands are positive away from the observed side. */
typedef struct {
    uint32_t stamp;
    float raw_mm, filtered_mm, normal_at_capture, closing, gap_now;
    unsigned pairs, frames, in_band, min_mm, max_mm;
} WallFollower;
static struct {
    WallFollower side;
    uint32_t stamp, fix_ms;
    float previous_wall, wall, brake_wall, right, wheel_speed, peak, accel;
    unsigned brakes;
    int min_left;
    float reference_position, reference_range, last_range, last_position;
    bool have_reference, travelling_echo;
    bool previous_valid, confirmed, braking;
    struct {
        uint32_t stamp;
        float first_near, last_near, beam_pad, first_open, low, high;
        unsigned opens;
        bool near, ridge, found;
    } edge;
} straight;
static const char *const kinds[]={"BAY","ENTRY","ROW","SHIFT","PARK"};
typedef enum { READY, RUN, STOPPING, DONE, STOPPED } State;
static const char *const states[]={"READY","RUN","STOPPING","DONE","STOPPED"};
static BaseBus bus;
/* Signed body velocities from the last complete FL/FR/RL/RR CAN poll. */
static struct {
    float forward_mm_s, left_mm_s;
    uint32_t oldest_ms;
    bool ready;
} row_wheels;
static wit_imu_t imu;
static State state;
static unsigned step, completed;
static const char *reason;
static bool have_yaw, complete_run, key_armed;
static uint32_t test_start_ms;
static uint8_t key_raw, key_held;
static uint32_t key_ms, control_ms, report_ms;
static float yaw0, yaw_error, trim, speed, origin_f, origin_l;
static struct {
    int64_t previous_counts;
    uint32_t wheel_ms;
    float wheel_yaw, wheel_rate, alignment, rate;
    bool wheel_reference, wheel_only, relocking;
} heading;
static float row_turn;
static struct {
    bool active, lateral_caught;
    int row_mm, at_min_mm;
    WallFollower side;
    float left_cmd, left_accel;
    uint32_t turn_ms;
    unsigned min_right, peak_back;
} reverse_leg;
typedef enum { ROW_FEEDBACK_OK, ROW_WAIT_GYRO, ROW_WAIT_WHEELS } RowWait;
static struct {
    unsigned gyro_waits, wheel_waits, command_lows, encoder_lows;
    RowWait last_wait;
    bool started, end_zone, command_high, encoder_high;
} row_diag;
typedef struct { unsigned frames, in_band, min_mm, max_mm; } GapReport;
static GapReport gap_report(const WallFollower *w) {
    return (GapReport){w->frames,w->in_band,w->min_mm,w->max_mm};
}
typedef struct {
    GapReport entry_gap, back_gap;
    int back_at_min_mm;
    unsigned number, max_gap, range_waits, cmd_lows, enc_lows, peak_normal, peak_yaw_cdeg;
    int right_mm, last_ch7, back_mm, back_min_right, back_peak;
    unsigned rear_hits, rear_min, front_holds, rear_holds, reversals, flank_slows;
    uint32_t entry_ms;
    int entry_forward, entry_right;
    uint32_t start_ms, row_ms;
    const char *row_end, *back_end;
} RowRecord;
enum { HISTORY_COUNT=4 };
static RowRecord history[HISTORY_COUNT];
static unsigned row_number;
static unsigned history_next, history_remaining;
static uint32_t history_sent_ms;
static bool recording_row;
static float progress, cross_error, front_dir, left_dir, length, target;
static int entry_peak_mm_s, entry_exit_mm_s;
static unsigned face, inner;
static bool settled, zero_started;
static uint32_t zero_ms;
static struct {
    uint32_t stamp, good_ms;
    float ref_p, ref_ray, closing_p, intercept;
    unsigned near_hits, hazard_hits, clear_hits;
    bool ref, closing, slow, hold;
} wall;
static struct {
    uint32_t stamp, fix_ms;
    float previous_end, previous_range, end;
    bool previous_valid, confirmed, braking_range, docking, coast_done;
} entry;
static struct {
    uint32_t stamp;
    unsigned near_hits, far_hits;
    float first_near, last_near, first_open;
    bool saw_ridge, found_edge;
} opening;
static struct { uint32_t stamp; unsigned count; bool hold; } flank[2];
static struct { unsigned step; int travel, ray; } logbook[N_POINTS];
static unsigned records, dump_index, dump_end;
static uint32_t dump_ms;
static char line[5+2*WIRE_SIZE+1];
static PcPickReceiver pc_targets;
static X5Station x5;
static uint32_t x5_report_ms, motion_still_ms;
static bool tracking_still, upper_ready;
static X5GyroStill bench_gyro;
static float sampled_yaw_rate;
static float rate_reference_yaw;
static uint32_t rate_reference_ms;
static bool have_yaw_rate;
static void send_x5(const VisionPacket *p);
static void x5_stop_base(void);
static const X5Callbacks x5_io={send_x5,x5_stop_base,upper_pick_start,upper_pick_abort};
static RowPatrol patrol;
static uint16_t lateral_milli[2]={1000,1000}; /* [right,left], measured ground/raw encoder. */
static float selected_scale(int direction) {
    return direction ? lateral_milli[direction>0]*.001f : 1.f;
}
static bool inspect_pending;
static unsigned inspect_axis;
static unsigned long inspect_ticket;
static void report_stow(void) {
    char data[220],msg[246];
    upper_pick_stow_report(data,sizeof data);
    snprintf(msg,sizeof msg,"ROW220 INSPECT %s\r\n",data);
    platform_uart_write(msg);
}
static bool row_right_trigger;
static bool row_open_selected;
static bool row_rolling_pick_selected;
static bool first_feedback_pending;
static uint32_t first_feedback_at;
/* On-demand idle CAN1 diagnostics. Only 24/27/3A, 1A, and 42 6C are transmitted. */
static struct {
    uint8_t id,query,next_part,used,data[36];
    bool waiting,complete;
    uint32_t since;
} power_read;
static const uint8_t power_ops[]={0x24,0x27,0x3a,0x42,0x1a};
enum { CFG_LEN=31, CFG_X_LEN=35, CFG_MAX_LEN=35, CFG_CURRENT=12, CFG_ADDRESS=18, CFG_STALL=21 };
enum { CFG_EMM_ACK_MODE=20, CFG_X_ACK_MODE=23, CFG_ACK_RECEIVE=1 };
enum { WHEEL_TORQUE_MIN_MA=1000, WHEEL_TORQUE_MAX_MA=5000 };
typedef enum { CFG_READ, CFG_READING, CFG_WRITE, CFG_ACK, CFG_VERIFY, CFG_VERIFYING } ConfigPhase;
static struct {
    uint8_t id, cfg_len, before[CFG_MAX_LEN], data[CFG_MAX_LEN], part, ack;
    uint16_t torque_ma, readback_ma;
    bool disable, complete, malformed, torque_failed;
    ConfigPhase phase;
    uint32_t since;
} wheel_cfg;
typedef enum {
    FW_IDLE, FW_READ, FW_WRITE, FW_SETTLE, FW_VERIFY,
    FW_CFG_READ, FW_CFG_WRITE, FW_CFG_ACK, FW_CFG_VERIFY,
    FW_PID_READ, FW_PID_WRITE, FW_PID_ACK, FW_PID_VERIFY,
    FW_STIFF_READ, FW_STIFF_WRITE, FW_STIFF_ACK, FW_STIFF_VERIFY
} FwPhase;
static struct {
    uint8_t id, end_id, verified_mask, flags, ack, part, used, cfg_len, buf[36];
    bool waiting, complete, malformed, target_x, auto_armed, switched;
    FwPhase phase;
    uint32_t since, last_attempt_ms;
} fw_sync;
static bool power_idle(void) {
    return state!=RUN && state!=STOPPING && !first_feedback_pending && bus.mode==BASE_OFF &&
           !x5.current.job && !x5_bench_locked(&x5);
}
static bool fw_sync_ready(void) {
    return !fw_sync.id && fw_sync.verified_mask==0x0Fu;
}
static bool fw_control_ack_enabled(uint8_t mode) {
    /* Receive, Both and Other acknowledge F3, F6 and FE on receipt. */
    return mode==CFG_ACK_RECEIVE || mode==3u || mode==4u;
}
static uint32_t fw_be32(const uint8_t *p) {
    return ((uint32_t)p[0]<<24)|((uint32_t)p[1]<<16)|((uint32_t)p[2]<<8)|p[3];
}
static void fw_put_be16(uint8_t *p,unsigned v) { p[0]=(uint8_t)(v>>8); p[1]=(uint8_t)v; }
static void fw_put_be32(uint8_t *p,uint32_t v) {
    p[0]=(uint8_t)(v>>24); p[1]=(uint8_t)(v>>16); p[2]=(uint8_t)(v>>8); p[3]=(uint8_t)v;
}
static void fw_sync_start_range(uint32_t now,uint8_t first_id,uint8_t last_id,bool target_x,bool auto_armed,bool keep_mask) {
    uint8_t keep=keep_mask ? fw_sync.verified_mask : 0u;
    for (uint8_t id=first_id;id<=last_id;++id) keep&=(uint8_t)~(1u<<(id-1u));
    memset(&fw_sync,0,sizeof fw_sync);
    fw_sync.id=first_id;
    fw_sync.end_id=last_id;
    fw_sync.verified_mask=keep;
    fw_sync.target_x=target_x;
    fw_sync.auto_armed=auto_armed;
    fw_sync.phase=FW_READ;
    fw_sync.since=now;
    /* Idle 35/3A polls are suspended during sync. A lost reply must not
       block the new transaction, which starts with a different opcode. */
    bus.idle_waiting=false;
}
static void fw_sync_start(uint32_t now,bool target_x,bool auto_armed) {
    fw_sync_start_range(now,1u,4u,target_x,auto_armed,false);
}
static void fw_sync_next_wheel(uint32_t now) {
    ++fw_sync.id;
    fw_sync.phase=FW_READ;
    fw_sync.waiting=fw_sync.complete=fw_sync.malformed=fw_sync.switched=false;
    fw_sync.part=fw_sync.used=0;
    fw_sync.since=now;
}
static bool fw_sync_rx_multi(const mc_frame_t *f,uint8_t op,bool exact35) {
    if (f->data[0]!=op || f->dlc<2u || f->dlc>8u) return false;
    if (fw_sync.complete || fw_sync.malformed) return true;
    unsigned part=f->id&255u;
    if (part!=fw_sync.part || (unsigned)fw_sync.used+f->dlc-1u>sizeof fw_sync.buf) {
        fw_sync.malformed=true;
        return true;
    }
    memcpy(fw_sync.buf+fw_sync.used,f->data+1,f->dlc-1u);
    fw_sync.used+=(uint8_t)(f->dlc-1u);
    ++fw_sync.part;
    if (exact35 ? ((fw_sync.used==CFG_X_LEN && fw_sync.buf[0]==0x25u) ||
                   (fw_sync.used==CFG_LEN && fw_sync.buf[0]==0x21u))
                : (f->dlc<8u)) {
        fw_sync.complete=true;
        fw_sync.waiting=false;
    }
    return true;
}
static bool fw_sync_receive(const mc_frame_t *f) {
    if (!fw_sync.id || !fw_sync.waiting || (f->id>>8)!=fw_sync.id || !f->dlc) return false;
    if (fw_sync.phase==FW_CFG_READ || fw_sync.phase==FW_CFG_VERIFY) return fw_sync_rx_multi(f,0x42u,true);
    if (fw_sync.phase==FW_PID_READ || fw_sync.phase==FW_PID_VERIFY) return fw_sync_rx_multi(f,0x21u,false);
    if (f->id&255u) return false;
    if ((fw_sync.phase==FW_READ || fw_sync.phase==FW_VERIFY) &&
        f->data[0]==0x1Au && (f->dlc==3u || f->dlc==4u) && f->data[f->dlc-1u]==0x6Bu) {
        fw_sync.flags=f->data[f->dlc-2u];
        fw_sync.complete=true;
        fw_sync.waiting=false;
        return true;
    }
    if ((fw_sync.phase==FW_STIFF_READ || fw_sync.phase==FW_STIFF_VERIFY) &&
        f->data[0]==0x23u && f->dlc==6u && f->data[5]==0x6Bu) {
        memcpy(fw_sync.buf,f->data+1,5);
        fw_sync.used=5u;
        fw_sync.complete=true;
        fw_sync.waiting=false;
        return true;
    }
    uint8_t ack_op=fw_sync.phase==FW_WRITE ? 0xD5u : fw_sync.phase==FW_CFG_ACK ? 0x48u :
                   fw_sync.phase==FW_PID_ACK ? 0x4Au : fw_sync.phase==FW_STIFF_ACK ? 0x4Bu : 0u;
    if (ack_op && f->data[0]==ack_op && f->dlc==3u && f->data[2]==0x6Bu) {
        fw_sync.ack=f->data[1];
        fw_sync.complete=true;
        fw_sync.waiting=false;
        return true;
    }
    return false;
}
static bool fw_sync_send_read(uint8_t op,uint8_t extra,uint8_t dlc,uint32_t now) {
    if (bus.idle_waiting) return false;
    mc_frame_t f={0};
    f.id=(uint32_t)fw_sync.id<<8; f.dlc=dlc; f.data[0]=op;
    if (dlc==3u) { f.data[1]=extra; f.data[2]=0x6Bu; } else f.data[1]=0x6Bu;
    if (!platform_can_send(NULL,&f)) return false;
    fw_sync.waiting=true; fw_sync.complete=fw_sync.malformed=false;
    fw_sync.part=fw_sync.used=0; fw_sync.ack=0; fw_sync.since=now;
    return true;
}
static void fw_sync_after_fw_ok(uint32_t now) {
    fw_sync.phase=FW_CFG_READ;
    fw_sync.part=fw_sync.used=0;
    fw_sync.waiting=fw_sync.complete=fw_sync.malformed=false;
    fw_sync.since=now;
}
static void fw_sync_poll(uint32_t now) {
    if (!power_idle() || power_read.id || wheel_cfg.id) {
        if (fw_sync.id) { fw_sync.id=0; fw_sync.waiting=fw_sync.complete=false; }
        return;
    }
    if (!fw_sync.id) {
        if (fw_sync.auto_armed && fw_sync.verified_mask!=0x0Fu &&
            (state==READY || state==DONE || state==STOPPED) &&
            !bus.fault && bus.speed_mask==15u && (uint32_t)(now-fw_sync.last_attempt_ms)>=1000u)
            fw_sync_start(now,bus.c.x_firmware,true);
        return;
    }
    char msg[96];
    if (fw_sync.phase==FW_READ && fw_sync.id<=fw_sync.end_id) {
        if (fw_sync.complete) {
            bool is_x=!(fw_sync.flags&2u);
            fw_sync.complete=fw_sync.waiting=false;
            if (is_x==fw_sync.target_x) {
                snprintf(msg,sizeof msg,"ROWFW id=%u ALREADY %s loop=%u\r\n",
                         fw_sync.id,is_x?"X":"EMM",(fw_sync.flags>>2)&1u);
                platform_uart_write(msg);
                fw_sync_after_fw_ok(now);
            } else {
                snprintf(msg,sizeof msg,"ROWFW id=%u SWITCH %s->%s\r\n",
                         fw_sync.id,is_x?"X":"EMM",fw_sync.target_x?"X":"EMM");
                platform_uart_write(msg);
                fw_sync.switched=true;
                fw_sync.phase=FW_WRITE;
                fw_sync.since=now;
            }
        } else if (fw_sync.waiting) {
            if (now-fw_sync.since>=220u) {
                snprintf(msg,sizeof msg,"ROWFW id=%u READ_TIMEOUT\r\n",fw_sync.id);
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else return;
        } else { fw_sync_send_read(0x1Au,0,2u,now); return; }
    }
    if (fw_sync.phase==FW_WRITE && fw_sync.id<=fw_sync.end_id) {
        if (fw_sync.complete) {
            fw_sync.complete=fw_sync.waiting=false;
            if (fw_sync.ack!=2u) {
                snprintf(msg,sizeof msg,"ROWFW id=%u WRITE_ACK=0x%02X\r\n",fw_sync.id,fw_sync.ack);
                platform_uart_write(msg);
            }
            fw_sync.phase=FW_SETTLE; fw_sync.since=now;
            return;
        } else if (fw_sync.waiting) {
            if (now-fw_sync.since>=250u) {
                snprintf(msg,sizeof msg,"ROWFW id=%u WRITE_TIMEOUT\r\n",fw_sync.id);
                platform_uart_write(msg);
                fw_sync.waiting=false; fw_sync.phase=FW_SETTLE; fw_sync.since=now;
            }
            return;
        } else if (!bus.idle_waiting) {
            mc_frame_t f={0};
            f.id=(uint32_t)fw_sync.id<<8; f.dlc=5;
            f.data[0]=0xD5u; f.data[1]=0x69u; f.data[2]=0x01u; f.data[3]=fw_sync.target_x?0u:1u; f.data[4]=0x6Bu;
            if (platform_can_send(NULL,&f)) { fw_sync.waiting=true; fw_sync.ack=0; fw_sync.since=now; }
            return;
        } else return;
    }
    if (fw_sync.phase==FW_SETTLE && fw_sync.id<=fw_sync.end_id) {
        if (now-fw_sync.since<120u) return;
        fw_sync.phase=FW_VERIFY; fw_sync.complete=fw_sync.waiting=false; fw_sync.since=now;
    }
    if (fw_sync.phase==FW_VERIFY && fw_sync.id<=fw_sync.end_id) {
        if (fw_sync.complete) {
            bool is_x=!(fw_sync.flags&2u);
            fw_sync.complete=fw_sync.waiting=false;
            if (is_x==fw_sync.target_x) {
                snprintf(msg,sizeof msg,"ROWFW id=%u SWITCHED %s\r\n",fw_sync.id,is_x?"X":"EMM");
                platform_uart_write(msg);
                fw_sync_after_fw_ok(now);
            } else {
                snprintf(msg,sizeof msg,"ROWFW id=%u MISMATCH flags=0x%02X\r\n",fw_sync.id,fw_sync.flags);
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            }
        } else if (fw_sync.waiting) {
            if (now-fw_sync.since>=220u) {
                snprintf(msg,sizeof msg,"ROWFW id=%u VERIFY_TIMEOUT\r\n",fw_sync.id);
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else return;
        } else { fw_sync_send_read(0x1Au,0,2u,now); return; }
    }
    if ((fw_sync.phase==FW_CFG_READ || fw_sync.phase==FW_CFG_VERIFY) && fw_sync.id<=fw_sync.end_id) {
        if (fw_sync.complete || fw_sync.malformed) {
            uint8_t *d=fw_sync.buf;
            bool verify=fw_sync.phase==FW_CFG_VERIFY;
            bool is_x_cfg=!fw_sync.malformed && fw_sync.used==CFG_X_LEN && d[0]==0x25u && d[1]==0x18u && d[34]==0x6Bu;
            bool is_emm_cfg=!fw_sync.malformed && fw_sync.used==CFG_LEN && d[0]==0x21u && d[1]==0x15u &&
                            d[CFG_ADDRESS]==fw_sync.id && d[30]==0x6Bu;
            fw_sync.waiting=fw_sync.complete=fw_sync.malformed=false;
            if (fw_sync.target_x && is_emm_cfg && !fw_sync.switched && !verify) {
                snprintf(msg,sizeof msg,"ROWFW id=%u TURBO_TO_X\r\n",fw_sync.id);
                platform_uart_write(msg);
                fw_sync.switched=true;
                fw_sync.part=fw_sync.used=0;
                fw_sync.phase=FW_WRITE; fw_sync.since=now;
            } else if (!(fw_sync.target_x ? is_x_cfg : is_emm_cfg)) {
                snprintf(msg,sizeof msg,"ROWFW id=%u CFG_INVALID op=42\r\n",fw_sync.id);
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else {
                unsigned ack_offset=is_x_cfg ? CFG_X_ACK_MODE : CFG_EMM_ACK_MODE;
                uint8_t ack_mode=d[ack_offset];
                bool repair_ack=!fw_control_ack_enabled(ack_mode);
                bool tune_x=is_x_cfg && !d[10] && !d[11] &&
                            (d[3]!=1u || d[9]!=1u || 256u*d[14]+d[15]!=X_TUNE_MAX_MA || d[25]!=X_TUNE_STALL_GUARD ||
                             256u*d[26]+d[27]!=X_TUNE_STALL_RPM || 256u*d[28]+d[29]!=X_TUNE_STALL_MA ||
                             256u*d[30]+d[31]!=X_TUNE_STALL_MS);
                if (repair_ack && (verify || (is_x_cfg && d[11]))) {
                    snprintf(msg,sizeof msg,"ROWFW id=%u ACK_MODE_UNVERIFIED mode=%u\r\n",fw_sync.id,ack_mode);
                    platform_uart_write(msg);
                    fw_sync_next_wheel(now);
                } else if (!verify && (repair_ack || tune_x)) {
                    if (repair_ack) {
                        snprintf(msg,sizeof msg,"ROWFW id=%u ACK_MODE_REPAIR mode=%u target=%u\r\n",
                                 fw_sync.id,ack_mode,CFG_ACK_RECEIVE);
                        platform_uart_write(msg);
                        d[ack_offset]=CFG_ACK_RECEIVE;
                    }
                    d[0]=0xD1u; d[1]=1u;
                    if (tune_x) {
                        d[3]=1u; d[9]=1u;
                        fw_put_be16(&d[14],X_TUNE_MAX_MA);
                        d[25]=X_TUNE_STALL_GUARD;
                        fw_put_be16(&d[26],X_TUNE_STALL_RPM);
                        fw_put_be16(&d[28],X_TUNE_STALL_MA);
                        fw_put_be16(&d[30],X_TUNE_STALL_MS);
                    } else if (is_emm_cfg) d[CFG_ADDRESS]=0; /* Keep the addressed drive's ID. */
                    fw_sync.cfg_len=fw_sync.used;
                    fw_sync.part=0; fw_sync.phase=FW_CFG_WRITE; fw_sync.since=now;
                } else {
                    if (verify) {
                        snprintf(msg,sizeof msg,"ROWFW id=%u ACK_MODE_VERIFIED mode=%u\r\n",fw_sync.id,ack_mode);
                        platform_uart_write(msg);
                    }
                    if (is_x_cfg) { fw_sync.phase=FW_PID_READ; fw_sync.since=now; }
                    else {
                        fw_sync.verified_mask|=(uint8_t)(1u<<(fw_sync.id-1u));
                        fw_sync_next_wheel(now);
                    }
                }
            }
        } else if (fw_sync.waiting) {
            if (now-fw_sync.since>=260u) {
                snprintf(msg,sizeof msg,"ROWFW id=%u CFG_TIMEOUT verify=%u\r\n",fw_sync.id,fw_sync.phase==FW_CFG_VERIFY);
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else return;
        } else { fw_sync_send_read(0x42u,0x6Cu,3u,now); return; }
    }
    if (fw_sync.phase==FW_CFG_WRITE && fw_sync.id<=fw_sync.end_id) {
        if (!bus.idle_waiting) {
            mc_frame_t f={0};
            unsigned offset=fw_sync.part*7u;
            unsigned take=fw_sync.cfg_len-offset;
            if (take>7u) take=7u;
            f.id=((uint32_t)fw_sync.id<<8)|fw_sync.part; f.dlc=(uint8_t)(take+1u); f.data[0]=0x48u;
            memcpy(f.data+1,fw_sync.buf+offset,take);
            if (platform_can_send(NULL,&f) && ++fw_sync.part==5u) {
                fw_sync.phase=FW_CFG_ACK; fw_sync.waiting=true; fw_sync.ack=0; fw_sync.since=now;
            }
        }
        return;
    }
    if (fw_sync.phase==FW_CFG_ACK && fw_sync.id<=fw_sync.end_id) {
        if ((fw_sync.complete || now-fw_sync.since>=260u) && now-fw_sync.since>=30u) {
            snprintf(msg,sizeof msg,"ROWFW id=%u CFG_WRITE ack=0x%02X\r\n",fw_sync.id,fw_sync.ack);
            platform_uart_write(msg);
            /* The previous mode may suppress even this write's reply. The
               readback must show that control acknowledgements are enabled. */
            fw_sync.waiting=fw_sync.complete=false; fw_sync.phase=FW_CFG_VERIFY; fw_sync.since=now;
        } else return;
    }
    if ((fw_sync.phase==FW_PID_READ || fw_sync.phase==FW_PID_VERIFY) && fw_sync.id<=fw_sync.end_id) {
        if (fw_sync.complete || fw_sync.malformed) {
            uint8_t *d=fw_sync.buf;
            bool verify=fw_sync.phase==FW_PID_VERIFY;
            bool ok=!fw_sync.malformed && fw_sync.used==17u && d[16]==0x6Bu;
            fw_sync.waiting=fw_sync.complete=fw_sync.malformed=false;
            if (!ok) {
                snprintf(msg,sizeof msg,"ROWFW id=%u PID_INVALID\r\n",fw_sync.id);
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else if (fw_be32(&d[8])==X_TUNE_VKP && fw_be32(&d[12])==X_TUNE_VKI) {
                fw_sync.phase=FW_STIFF_READ; fw_sync.since=now;
            } else if (verify) {
                snprintf(msg,sizeof msg,"ROWFW id=%u PID_MISMATCH vkp=%lu vki=%lu\r\n",
                         fw_sync.id,(unsigned long)fw_be32(&d[8]),(unsigned long)fw_be32(&d[12]));
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else {
                memmove(d+2,d,8);
                d[0]=0xC3u; d[1]=1u;
                fw_put_be32(&d[10],X_TUNE_VKP);
                fw_put_be32(&d[14],X_TUNE_VKI);
                d[18]=0x6Bu;
                fw_sync.part=0; fw_sync.phase=FW_PID_WRITE; fw_sync.since=now;
            }
        } else if (fw_sync.waiting) {
            if (now-fw_sync.since>=260u) {
                snprintf(msg,sizeof msg,"ROWFW id=%u PID_TIMEOUT\r\n",fw_sync.id);
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else return;
        } else { fw_sync_send_read(0x21u,0,2u,now); return; }
    }
    if (fw_sync.phase==FW_PID_WRITE && fw_sync.id<=fw_sync.end_id) {
        if (!bus.idle_waiting) {
            mc_frame_t f={0};
            unsigned offset=fw_sync.part*7u;
            unsigned take=19u-offset>7u ? 7u : 19u-offset;
            f.id=((uint32_t)fw_sync.id<<8)|fw_sync.part; f.dlc=(uint8_t)(take+1u); f.data[0]=0x4Au;
            memcpy(f.data+1,fw_sync.buf+offset,take);
            if (platform_can_send(NULL,&f) && ++fw_sync.part==3u) {
                fw_sync.phase=FW_PID_ACK; fw_sync.waiting=true; fw_sync.ack=0; fw_sync.since=now;
            }
        }
        return;
    }
    if (fw_sync.phase==FW_PID_ACK && fw_sync.id<=fw_sync.end_id) {
        if ((fw_sync.complete || now-fw_sync.since>=260u) && now-fw_sync.since>=30u) {
            snprintf(msg,sizeof msg,"ROWFW id=%u PID_WRITE ack=0x%02X\r\n",fw_sync.id,fw_sync.ack);
            platform_uart_write(msg);
            fw_sync.waiting=fw_sync.complete=false; fw_sync.phase=FW_PID_VERIFY; fw_sync.since=now;
        } else return;
    }
    if ((fw_sync.phase==FW_STIFF_READ || fw_sync.phase==FW_STIFF_VERIFY) && fw_sync.id<=fw_sync.end_id) {
        if (fw_sync.complete || fw_sync.malformed) {
            uint8_t *d=fw_sync.buf;
            bool verify=fw_sync.phase==FW_STIFF_VERIFY;
            bool ok=!fw_sync.malformed && fw_sync.used==5u && d[4]==0x6Bu;
            fw_sync.waiting=fw_sync.complete=fw_sync.malformed=false;
            if (!ok) {
                snprintf(msg,sizeof msg,"ROWFW id=%u STIFF_INVALID\r\n",fw_sync.id);
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else if (fw_be32(&d[0])==X_TUNE_STIFF) {
                fw_sync.verified_mask|=(uint8_t)(1u<<(fw_sync.id-1u));
                snprintf(msg,sizeof msg,"ROWFW id=%u X42S_VERIFIED vkp=%u vki=%u stiff=%lu\r\n",
                         fw_sync.id,X_TUNE_VKP,X_TUNE_VKI,(unsigned long)fw_be32(&d[0]));
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else if (verify) {
                snprintf(msg,sizeof msg,"ROWFW id=%u STIFF_MISMATCH stiff=%lu\r\n",
                         fw_sync.id,(unsigned long)fw_be32(&d[0]));
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else {
                fw_sync.phase=FW_STIFF_WRITE; fw_sync.since=now;
            }
        } else if (fw_sync.waiting) {
            if (now-fw_sync.since>=260u) {
                snprintf(msg,sizeof msg,"ROWFW id=%u STIFF_TIMEOUT\r\n",fw_sync.id);
                platform_uart_write(msg);
                fw_sync_next_wheel(now);
            } else return;
        } else { fw_sync_send_read(0x23u,0,2u,now); return; }
    }
    if (fw_sync.phase==FW_STIFF_WRITE && fw_sync.id<=fw_sync.end_id) {
        if (!bus.idle_waiting) {
            mc_frame_t f={0};
            f.id=(uint32_t)fw_sync.id<<8; f.dlc=8;
            f.data[0]=0x4Bu; f.data[1]=0x57u; f.data[2]=1u;
            fw_put_be32(&f.data[3],X_TUNE_STIFF);
            f.data[7]=0x6Bu;
            if (platform_can_send(NULL,&f)) {
                fw_sync.phase=FW_STIFF_ACK; fw_sync.waiting=true; fw_sync.ack=0; fw_sync.since=now;
            }
        }
        return;
    }
    if (fw_sync.phase==FW_STIFF_ACK && fw_sync.id<=fw_sync.end_id) {
        if ((fw_sync.complete || now-fw_sync.since>=260u) && now-fw_sync.since>=30u) {
            snprintf(msg,sizeof msg,"ROWFW id=%u STIFF_WRITE ack=0x%02X\r\n",fw_sync.id,fw_sync.ack);
            platform_uart_write(msg);
            fw_sync.waiting=fw_sync.complete=false; fw_sync.phase=FW_STIFF_VERIFY; fw_sync.since=now;
        } else return;
    }
    if (fw_sync.id>fw_sync.end_id) {
        fw_sync.id=0;
        fw_sync.last_attempt_ms=now;
        snprintf(msg,sizeof msg,"ROWFW DONE target=%s verified=0x%X\r\n",
                 fw_sync.target_x?"X":"EMM",(unsigned)fw_sync.verified_mask);
        platform_uart_write(msg);
    }
}
static bool power_receive(const mc_frame_t *f) {
    if (!power_read.waiting || f->id>>8!=power_read.id || f->dlc<2 || f->dlc>8 ||
        f->data[0]!=power_ops[power_read.query]) return false;
    if ((f->id&255)!=power_read.next_part || (unsigned)power_read.used+f->dlc-1u>sizeof power_read.data)
        return true; /* Free-running/duplicate fragments cannot complete this transaction. */
    memcpy(power_read.data+power_read.used,f->data+1,f->dlc-1);
    power_read.used+=(uint8_t)(f->dlc-1);
    ++power_read.next_part;
    if (f->dlc<8 || (power_ops[power_read.query]==0x42 && power_read.used==CFG_X_LEN && power_read.data[0]==0x25)) {
        power_read.complete=true;
        power_read.waiting=false;
    }
    return true;
}
static void power_poll(uint32_t now) {
    if (!power_read.id) return;
    if (!power_idle()) {
        power_read.id=0;power_read.waiting=false;
        platform_uart_write("ROWPOWER CANCEL ACTIVE\r\n");return;
    }
    unsigned op=power_ops[power_read.query];
    if (power_read.complete || now-power_read.since>=220u) {
        char msg[140]; const uint8_t *d=power_read.data;
        if (op==0x3a && power_read.complete && power_read.used==2 && d[1]==0x6b)
            snprintf(msg,sizeof msg,"ROWPOWER id=%u flags=0x%02X enabled=%u stall=%u protected=%u\r\n",
                     power_read.id,d[0],d[0]&1u,(d[0]>>2)&1u,(d[0]>>3)&1u);
        else if ((op==0x24 || op==0x27) && power_read.complete && power_read.used==3 && d[2]==0x6b)
            snprintf(msg,sizeof msg,"ROWPOWER id=%u %s=%u\r\n",power_read.id,op==0x24?"bus_mV":"phase_mA",256u*d[0]+d[1]);
        else if (op==0x42 && power_read.complete && power_read.used==31 && d[0]==0x21 && d[1]==0x15 &&
                 d[18]==power_read.id && d[30]==0x6b) {
            snprintf(msg,sizeof msg,"ROWPOWER id=%u stall_guard=%u stall_rpm=%u stall_mA=%u stall_ms=%u\r\n",
                     power_read.id,d[21],256u*d[22]+d[23],256u*d[24]+d[25],256u*d[26]+d[27]);
            platform_uart_write(msg);
            snprintf(msg,sizeof msg,"ROWPOWER id=%u open_mA=%u closed_stall_max_mA=%u output_limit_raw=%u\r\n",
                     power_read.id,256u*d[10]+d[11],256u*d[12]+d[13],256u*d[14]+d[15]);
        } else if (op==0x42 && power_read.complete && power_read.used==CFG_X_LEN && d[0]==0x25 && d[1]==0x18 &&
                   d[34]==0x6b) {
            snprintf(msg,sizeof msg,"ROWPOWER id=%u stall_guard=%u stall_rpm=%u stall_mA=%u stall_ms=%u\r\n",
                     power_read.id,d[25],256u*d[26]+d[27],256u*d[28]+d[29],256u*d[30]+d[31]);
            platform_uart_write(msg);
            snprintf(msg,sizeof msg,"ROWPOWER id=%u open_mA=%u closed_stall_max_mA=%u output_limit_raw=%u\r\n",
                     power_read.id,256u*d[12]+d[13],256u*d[14]+d[15],256u*d[16]+d[17]);
        } else if (op==0x1a && power_read.complete && (power_read.used==2 || power_read.used==3) &&
                   d[power_read.used-1]==0x6b) {
            unsigned flags=d[power_read.used-2]; /* Low option byte, both driver variants. */
            snprintf(msg,sizeof msg,"ROWPOWER id=%u fw=%s loop=%u raw_per_rpm=%u\r\n",power_read.id,
                     flags&2u?"EMM":"X",(flags>>2)&1u,flags&2u?(flags&128u?10u:1u):0u);
        }
        else snprintf(msg,sizeof msg,"ROWPOWER id=%u op=%02X %s\r\n",power_read.id,op,
                      power_read.complete?"UNRECOGNIZED_REPLY":"TIMEOUT");
        platform_uart_write(msg);
        power_read.complete=power_read.waiting=false;power_read.used=power_read.next_part=0;
        if (++power_read.query==sizeof power_ops) {power_read.query=0;++power_read.id;}
        if (power_read.id>4) {power_read.id=0;platform_uart_write("ROWPOWER DONE\r\n");return;}
        power_read.since=now;
    }
    if (!power_read.waiting && !bus.idle_waiting) {
        op=power_ops[power_read.query];
        mc_frame_t f={0};f.id=(uint32_t)power_read.id<<8;f.dlc=op==0x42?3:2;
        f.data[0]=(uint8_t)op;f.data[1]=0x6c;f.data[f.dlc-1]=0x6b;
        if (platform_can_send(NULL,&f)) power_read.waiting=true;
    }
}
static float row_forward_command, row_left_command, row_forward_feedback;
static uint32_t jog_drive_report_ms;
static uint32_t training_trace_ms;
static float training_peak_yaw;
/* Fault handling may already have released the training controller while
   the sensor trace still belongs to the braking chassis. */
static struct {
    bool active,stop_seen;
    uint32_t run,stop_ms;
    float reference;
    int slip,trim100,speed_mm_s,stop_yaw100,stop_peak100;
    char terminal[128];
} trace_leg;
static uint32_t jog_end_ms;
static bool jog_end_coast;
static uint32_t jog_zero_since;
static struct {
    NavRange latest[2], previous[2];
    uint32_t wait_ms, wait_stamp[2];
} jog_faces;
enum { ALIGN_NONE, ALIGN_START, ALIGN_END };
static float selected_yaw_bias[2]; /* Explicitly selected RAM profile, deg/s. */
static struct {
    bool active, leg, adaptive;
    int next, align;
    uint32_t align_ms;
    uint32_t pair_wait_ms, wait_stamp[2];
    float reference_diff, align_x, align_s, settle_forward, settle_turn;
    float yaw_deg, bias[2], steady_s, sample_s, trim_sum;
    int previous_slip[2];
    float previous_yaw_bias[2];
} training;

/* Axial distance from the rear range window to the rearmost fixture. */
static int jog_rear_overhang_mm=10;
static bool jog_rear_overhang_set;
/* Indexed by travel direction (0 right, 1 left), in mm of normal command
   per metre of travel. Calibration is chassis/load specific. */
static int jog_slip_milli[2]={200,0}, jog_saved_slip_milli[2]={200,0};
static float jog_learned_drift[2]={0.f,0.f};

static void training_cancel(void) {
    if (training.adaptive) {
        memcpy(jog_slip_milli,training.previous_slip,sizeof jog_slip_milli);
        memcpy(selected_yaw_bias,training.previous_yaw_bias,sizeof selected_yaw_bias);
    }
    memset(&training,0,sizeof training);
    training.next=-1;
    memcpy(training.bias,selected_yaw_bias,sizeof training.bias);
}
static void training_stop(const char *why) {
    if (training.leg && state==STOPPING) { complete_run=false; reason=why; }
    training_cancel();
}

typedef struct {
    uint32_t ms;
    uint16_t dt_ms;
    uint8_t pass_mask,body_ok;
    int16_t side10,forward10,order10[4],measured10[4],demand10[4],matched10[4];
    uint16_t support_ms[4];
} JogTractionWindow;
static struct {
    uint32_t run,start_ms,count;
    JogTractionWindow windows[16];
} jog_traction_log;
static struct {
    uint32_t start_ms, sample_ms, launch_ms, progress_ms;
    int64_t start_position[4];
    float rpm_ms[4], start_s, progress_s;
    float start_x, demand[4], matched[4], net_order[4];
    uint32_t support_ms[4];
    int64_t last_encoder[4];
    BaseOrderSample previous[4];
    float lead_trim[4];
    float launch_limit;
    int lead_sign[4];
    unsigned launch_good_windows;
    bool following, follow_hold, progress_started, launch_released;
} jog_tracking;
typedef struct {
    uint32_t first_ms, last_ms;
    bool active;
} JogStallSample;
typedef enum { JOG_RECOVERY_IDLE, JOG_RECOVERY_UNLOAD, JOG_RECOVERY_PROBE, JOG_RECOVERY_HOLD } JogRecoveryPhase;
static struct {
    JogRecoveryPhase phase;
    uint32_t since;
    float recovery_s, probe_s;
    unsigned attempts;
} jog_recovery;
static struct {
    uint32_t cycle, sent_ms, attempt_ms;
    uint8_t slot, pending_op, id, wheel, window_ms, stalled_id;
    int32_t goal_raw;
    JogStallSample stall[4];
} jog_load;

static bool running_lateral_jog(void) {
    return (mission==BASE_JOG || mission==ROW220) && patrol.direction!=0 && state==RUN && bus.mode==BASE_CYCLE && !bus.fault;
}
static void jog_load_poll(uint32_t now) {
    /* Only spend the idle tail of a completed CAN control cycle. The motion
       scheduler never consults this request or waits for a load sample. */
    if (!running_lateral_jog() || now-jog_load.sent_ms>=jog_load.window_ms) jog_load.pending_op=0;
    uint32_t elapsed=now-bus.cycle_ms;
    if (!running_lateral_jog() || bus.waiting || bus.step!=0 || !bus.batch_submitted ||
        bus.sync_zero || power_read.id || jog_load.cycle==bus.cycle_ms || now-jog_load.attempt_ms<40u ||
        bus.c.period_ms<5u || elapsed>bus.c.period_ms-5u) return;
    jog_load.cycle=bus.cycle_ms;
    jog_load.attempt_ms=now;
    unsigned slot=jog_load.slot, wheel=slot%4u;
    jog_load.slot=(uint8_t)((slot+1u)%8u);
    jog_load.pending_op=0;
    if (!bus.batch[wheel]) return;
    uint8_t op=slot<4u ? 0x27u : 0x24u;
    mc_frame_t f={0};
    f.id=(uint32_t)bus.c.id[wheel]<<8; f.dlc=2; f.data[0]=op; f.data[1]=0x6b;
    if (!platform_can_send_optional(&f)) return;
    jog_load.pending_op=op;
    jog_load.id=bus.c.id[wheel];
    jog_load.wheel=(uint8_t)wheel;
    jog_load.goal_raw=bus.batch[wheel];
    jog_load.sent_ms=now;
    uint32_t remaining=bus.c.period_ms-elapsed-1u;
    jog_load.window_ms=(uint8_t)(remaining<10u?remaining:10u);
}
static void jog_check_stall(unsigned wheel,unsigned phase_mA,uint32_t now) {
    (void)wheel; (void)phase_mA; (void)now;
}
static bool jog_load_receive(const mc_frame_t *f,uint32_t now) {
    if (!jog_load.pending_op || now-jog_load.sent_ms>=jog_load.window_ms ||
        f->id!=((uint32_t)jog_load.id<<8) || !f->dlc) return false;
    if (f->data[0]!=jog_load.pending_op && f->data[0]!=0u) return false;
    if (!f->data[0] && (!running_lateral_jog() || (bus.waiting && bus.expect_id==jog_load.id)))
        return false;
    uint8_t op=jog_load.pending_op;
    jog_load.pending_op=0;
    if (!running_lateral_jog() || f->data[0]!=op || f->dlc!=4 || f->data[3]!=0x6b) return true;
    unsigned value=256u*f->data[1]+f->data[2];
    if (op==0x27u) jog_check_stall(jog_load.wheel,value,now);
    char msg[150];
    snprintf(msg,sizeof msg,"JOGLOAD run=%lu start_ms=%lu req_ms=%lu ms=%lu id=%u goal_raw=%ld s=%ld %s=%u\r\n",
             (unsigned long)patrol.run_id,(unsigned long)patrol.since,(unsigned long)jog_load.sent_ms,
             (unsigned long)now,jog_load.id,(long)jog_load.goal_raw,lroundf(patrol.s),
             op==0x27?"phase_mA":"bus_mV",value);
    platform_uart_log_optional(msg);
    return true;
}
static VisionPacket pending_row_detail;
static void record_row_detail(const RowSnapshot *s) {
    memset(&pending_row_detail,0,sizeof pending_row_detail);
    if (s->servo_enabled && s->target_id && (s->phase==RW_APPROACH || s->phase==RW_STATION)) {
        pending_row_detail.op=V_ROW_SERVO_STATE;
        pending_row_detail.job=s->run_id;
        pending_row_detail.seq=s->board_ms;
        pending_row_detail.xyz[0]=(int16_t)patrol.stop_mm;
        pending_row_detail.xyz[1]=(int16_t)((uint32_t)patrol.stop_mm>>16);
        pending_row_detail.xyz[2]=(int16_t)patrol.fine_count;
        pending_row_detail.claw[0]=(int16_t)s->target_id;
        pending_row_detail.claw[1]=(int16_t)(s->target_id>>16);
        /* Advertise queued picks and along-row fine alignment without auto-lean. */
        pending_row_detail.claw[2]=4|(patrol.fine_since!=0u);
        return;
    }
    if (!s->right_trigger || !s->pose_valid || s->phase!=RW_SCOUT || !s->run_id) return;
    float peak=fmaxf(patrol.velocity,patrol.command);
    float needed=patrol.open_field ? arc_row_open_stop_mm(&arc.row,peak) : row_ridge_stop_mm(peak);
    pending_row_detail.op=V_ROW_BRAKE_RIGHT;pending_row_detail.job=s->run_id;pending_row_detail.seq=s->board_ms;
    pending_row_detail.xyz[0]=(int16_t)lroundf(fminf(32767.f,fmaxf(0.f,patrol.command)));
    pending_row_detail.xyz[1]=patrol.open_field ? 650 : 350;
    pending_row_detail.xyz[2]=(int16_t)ceilf(fminf(32767.f,needed));
}
static RowSnapshot row_snapshot(uint32_t now);
static bool row_observing(uint32_t now) {
    return state==RUN && mission==ROW220 && patrol.phase==RW_SCOUT && patrol.observation_ms &&
           now-patrol.observation_ms<=900u;
}
static void report_row_drive(uint32_t now) {
    char text[224];
    RowSnapshot current=row_snapshot(now);
    if (mission==BASE_JOG)
        current.pose_valid=patrol.pose_valid && bus.od_fresh && now-bus.od_ms<=bus.c.fresh_ms &&
                           wit_imu_yaw_fresh(&imu,now,200u) && !bus.fault;
    int goal[4],feedback[4];
    float scale=bus.c.wire_per_rpm ? (float)bus.c.wire_per_rpm : 1.f;
    for (unsigned i=0;i<4;++i) {
        goal[i]=(int)lroundf((float)(bus.applied[i]*bus.c.sign[i])/scale);
        feedback[i]=(int)lroundf(bus.speed_rpm[i]);
    }
    snprintf(text,sizeof text,"ROWDRV t=%lu run=%lu ph=%u pose=%u obs=%u s=%d x=%d line=%d yaw10=%d rate10=%d turn10=%d cmdFL=%d/%d velFL=%d/%d wheelGoal=%d/%d/%d/%d rpm=%d/%d/%d/%d\r\n",
             (unsigned long)now,(unsigned long)patrol.run_id,(unsigned)patrol.phase,(unsigned)current.pose_valid,
             (unsigned)row_observing(now),
             (int)lroundf(patrol.s),(int)lroundf(bus.od.x_mm),(int)lroundf(patrol.line_x),
             (int)lroundf(-yaw_error*10.f),(int)lroundf(heading.rate*10.f),(int)lroundf(row_turn*10.f),
             (int)lroundf(row_forward_command),(int)lroundf(row_left_command),(int)lroundf(row_forward_feedback),
             (int)lroundf(patrol.direction*patrol.velocity),goal[0],goal[1],goal[2],goal[3],
             feedback[0],feedback[1],feedback[2],feedback[3]);
    platform_uart_write(text);
}
static void report_ridge_line(uint32_t now) {
    NavRange r[4];
    rows_laser_snapshot(r);
    const NavRange *f=&r[NAV_FRONT],*b=&r[NAV_REAR];
    bool tracked=(mission==ROW220 || mission==BASE_JOG) && patrol.have_line && !patrol.open_field;
    char msg[162];
    snprintf(msg,sizeof msg,"ROWLINE F/B=%d/%d age_ms=%ld/%ld haveLine=%u sinceLine_mm=%ld wheelMask=%X posMask=%X imuFresh=%u\r\n",
             f->kind==NAV_HIT?(int)lroundf(f->mm):-1,b->kind==NAV_HIT?(int)lroundf(b->mm):-1,
             f->stamp_ms?(long)(now-f->stamp_ms):-1L,b->stamp_ms?(long)(now-b->stamp_ms):-1L,
             (unsigned)tracked,tracked?lroundf(fabsf(patrol.s-patrol.wall_s)):-1L,
             (unsigned)bus.speed_mask,(unsigned)bus.pos_mask,(unsigned)wit_imu_yaw_fresh(&imu,now,200u));
    platform_uart_write(msg);
}
static void report_row_lasers(uint32_t now) {
    NavRange r[NAV_SENSOR_COUNT]; int mm[NAV_SENSOR_COUNT];
    rows_laser_snapshot(r);
    for (unsigned i=0;i<NAV_SENSOR_COUNT;++i)
        mm[i]=r[i].kind==NAV_HIT && now-r[i].stamp_ms<=bus.nav.range_age_ms ?
              (int)lroundf(r[i].mm) : -1;
    char msg[60];
    snprintf(msg,sizeof msg,"ROWLASER F/B/L/R=%d/%d/%d/%d\r\n",
             mm[NAV_FRONT],mm[NAV_REAR],mm[NAV_LEFT],mm[NAV_RIGHT]);
    platform_uart_write(msg);
}
static RowWire row_wire;
static uint32_t row_now;
static bool row_plan(uint32_t id,int32_t stop);
static bool row_pick(uint8_t mark,uint16_t length_dmm,uint16_t lift_deg,uint32_t now);
static bool row_skip(void);
static bool row_ready(void);
static bool row_retarget(int32_t stop,uint8_t lean_mm);
static bool row_fine(int32_t stop);
static bool row_wheels_still(uint32_t now);
static const RowWireIO row_io={row_plan,row_pick,row_skip,row_ready,send_x5,row_retarget,row_fine};
static void pick_reply(void *uart,const char *message){
    (void)uart;
    platform_uart_write(message);
}
static PcPickPort pick_port={NULL,pick_reply,NULL,NULL};
void course_bind_pick_uart(void *uart,PcPickWrite write){
    pick_port.uart=uart;
    pick_port.write=write?write:pick_reply;
}
bool course_bind_pick_mission(Mission *station){
    Mission *prior=pick_port.controller;
    if(state==RUN || state==STOPPING || (station && (!station->stationary || station->expired)))
        return false;
    if(prior && prior!=station && !arms_clear_to_drive(&prior->arms))return false;
    pick_port.controller=station;
    pick_port.submit=station?mission_submit_pc_pick:NULL;
    return true;
}
static void stop_pc_pick(uint32_t now){
    x5_bench_cancel(&x5,&x5_io);
    upper_pick_abort();
    x5_station_abort(&x5,&x5_io);
    Mission *station=pick_port.controller;
    if(station){
        arms_abort(&station->arms,now);
        station->expired=true;
    }
}
bool course_pick_line(const char *request,uint32_t now){
    (void)now;
    if (strncmp(request,"pick ",5)) return false;
    pick_port.write(pick_port.uart,"PICK use X5 Ethernet UDP\r\n");
    return true;
}
bool course_last_pick(unsigned extend_id,VisionPacket *target,uint8_t *result){
    if((extend_id!=3 && extend_id!=4)||!target||!result)return false;
    unsigned side=extend_id-3;
    if(!pc_targets.last[side].job)return false;
    *target=pc_targets.last[side];
    *result=pc_targets.result[side];
    return true;
}
static void report_pc_pick(unsigned extend_id){
    VisionPacket target;
    uint8_t result;
    char response[128];
    if(course_last_pick(extend_id,&target,&result)){
        snprintf(response,sizeof response,
                 "PICK1 job=%lu lift=%u cw_deg=%u extend=%u mm=%u.%u jaw=%u receipt=%u\r\n",
                 (unsigned long)target.job,extend_id-2,(unsigned)pick_height_cw_deg(target.claw[0]),
                 extend_id,(unsigned)target.claw[1]/10,(unsigned)target.claw[1]%10,extend_id+2,(unsigned)result);
    }else snprintf(response,sizeof response,"PICK1 extend=%u empty\r\n",extend_id);
    pick_port.write(pick_port.uart,response);
}
static unsigned line_len;

static float clamp(float v,float lo,float hi) { return fminf(hi,fmaxf(lo,v)); }
static bool hit(const NavRange *r,uint32_t now) {
    return r->kind==NAV_HIT && r->mm>0 && now-r->stamp_ms<=FRESH_MS;
}
static bool new_sample(const NavRange *r,uint32_t *stamp) {
    if ((int32_t)(r->stamp_ms-*stamp)<=0) return false;
    *stamp=r->stamp_ms;
    return true;
}
static unsigned opposite(unsigned f) {
    return f==NAV_LEFT ? NAV_RIGHT : NAV_LEFT;
}
static bool right_wall_leg(void) {
    return path[step].kind==ROW && face==NAV_RIGHT;
}
/* Count high-to-low transitions once. These are sideways velocity readings
   (mm/s), not four individual wheel stops. */
static void count_row_low(float velocity,bool *high,unsigned *count) {
    float magnitude=fabsf(velocity);
    if (magnitude>=80.f) *high=true;
    else if (*high && magnitude<=12.f) {
        ++*count;
        *high=false;
    }
}
static void row_feedback_wait(RowWait wait) {
    if (!right_wall_leg() || !row_diag.started) return;
    if (row_diag.last_wait!=wait) {
        if (wait==ROW_WAIT_GYRO) ++row_diag.gyro_waits;
        else ++row_diag.wheel_waits;
    }
    row_diag.last_wait=wait;
    if (!row_diag.end_zone)
        count_row_low(0.f,&row_diag.command_high,&row_diag.command_lows);
}
static void observe_row_motion(const NavRange *right,uint32_t now,float command,float measured) {
    row_diag.last_wait=ROW_FEEDBACK_OK;
    if (hit(right,now)) {
        if (right->mm<=105.f) row_diag.end_zone=true;
        else if (right->mm>=135.f) row_diag.end_zone=false;
    }
    if (row_diag.end_zone) {
        row_diag.command_high=row_diag.encoder_high=false;
        return;
    }
    if (fabsf(measured)>=80.f) row_diag.started=true;
    if (!row_diag.started) return;
    count_row_low(command,&row_diag.command_high,&row_diag.command_lows);
    count_row_low(measured,&row_diag.encoder_high,&row_diag.encoder_lows);
}
static float wheel_guard_scale=1.f;
static float wheel_cmd_rpm[4]={0};
static float wheel_vec_rate=0.f;
static float wheel_sync_trim[4]={0};
static float wheel_over_trim[4]={0};
static float wheel_sent_rpm[4]={0};
static bool wheel_cmd_active=false, wheel_sent_valid=false;
static float cruise_vel_i=0.f;
static struct {
    uint32_t front_ms, rear_ms, pinch_ms;
    uint8_t front_hits, rear_hits, pinch_hits;
    float push_cmd;
} laser_guard;
static void reset_wheel_smoother(void) {
    wheel_guard_scale=1.f;
    memset(wheel_cmd_rpm,0,sizeof wheel_cmd_rpm);
    wheel_vec_rate=0.f;
    memset(wheel_sync_trim,0,sizeof wheel_sync_trim);
    memset(wheel_over_trim,0,sizeof wheel_over_trim);
    memset(wheel_sent_rpm,0,sizeof wheel_sent_rpm);
    wheel_cmd_active=false;
    wheel_sent_valid=false;
    cruise_vel_i=0.f;
    memset(&laser_guard,0,sizeof laser_guard);
}
static void send_zero(uint32_t now) {
    const float zero[4]={0};
    speed=0;
    straight.accel=0;
    arc.forward=arc.right=0;
    arc.entry.fwd=arc.entry.right=arc.entry.accel=0;
    arc.corner.command_forward=arc.corner.command_right=0;
    arc.row.speed=arc.row.forward_trim=0;
    arc.row.right_accel=arc.row.trim_accel=0;
    reverse_leg.left_cmd=reverse_leg.left_accel=0;
    row_turn=0; row_forward_command=row_left_command=0.f;
    reset_wheel_smoother();
    base_command_raw(&bus,zero,now);
}
static void report_base_wheels(uint32_t now) {
    char flags[4][3],rpm[4][10],msg[100];
    for (unsigned i=0;i<4;++i) {
        const BaseWheelStop *s=&bus.stop[i];
        if (s->flags_valid && now-s->flags_ms<=bus.c.fresh_ms)
            snprintf(flags[i],sizeof flags[i],"%02X",(unsigned)s->flags);
        else strcpy(flags[i],"-");
        if ((bus.speed_mask&(1u<<i)) && now-bus.speed_ms[i]<=bus.c.fresh_ms)
            snprintf(rpm[i],sizeof rpm[i],"%ld",lroundf(bus.speed_rpm[i]));
        else strcpy(rpm[i],"-");
    }
    snprintf(msg,sizeof msg,"BASEWHEELS ms=%lu flags=%s/%s/%s/%s rpm=%s/%s/%s/%s\r\n",
             (unsigned long)now,flags[0],flags[1],flags[2],flags[3],rpm[0],rpm[1],rpm[2],rpm[3]);
    platform_uart_write(msg);
    snprintf(msg,sizeof msg,"BASELOOP approach_ms=%u scout_can_ms=%u can_min_ms=%u position_interval_ms=%lu\r\n",
             (unsigned)ROW_APPROACH_PERIOD_MS,(unsigned)ROW_SCOUT_CAN_PERIOD_MS,
             (unsigned)bus.c.period_ms,(unsigned long)bus.sample_interval_ms);
    platform_uart_write(msg);
    snprintf(msg,sizeof msg,"ROWFWSYNC ready=%u target=%s active=%u verified=0x%X\r\n",
             (unsigned)fw_sync_ready(),bus.c.x_firmware?"X":"EMM",(unsigned)fw_sync.id,(unsigned)fw_sync.verified_mask);
    platform_uart_write(msg);
}
static void report_base_fault(void) {
    const BaseFaultInfo *f=&bus.first_fault;
    if (f->cause==BASE_ERR_NONE) {
        platform_uart_write("BASEFAULT none\r\n");
        return;
    }
    char raw[17]={0}, msg[238];
    for (unsigned i=0;i<f->frame.dlc && i<8;++i)
        snprintf(raw+2*i,3,"%02X",(unsigned)f->frame.data[i]);
    snprintf(msg,sizeof msg,"BASEFAULT cause=%s run=%lu ms=%lu mode=%u step=%u id=%u op=%02X elapsed_ms=%lu limit_ms=%lu can_id=%lX dlc=%u data=%s delta_mm10=%ld limit_mm10=%ld\r\n",
             base_fault_name(f->cause),(unsigned long)patrol.run_id,(unsigned long)f->at_ms,
             (unsigned)f->mode,(unsigned)f->step,(unsigned)f->id,(unsigned)f->opcode,
             (unsigned long)f->since_ms,(unsigned long)f->limit_ms,(unsigned long)f->frame.id,
             (unsigned)f->frame.dlc,raw,lroundf(f->delta_mm*10.f),lroundf(f->limit_mm*10.f));
    platform_uart_write(msg);
    if (f->id && f->id<=4) {
        const BaseFaultDrive *d=&bus.fault_drive;
        char flags[7]="NA",speed_value[12]="NA",voltage[8]="NA";
        if (d->valid&1) snprintf(flags,sizeof flags,"0x%02X",d->flags);
        if (d->valid&2) snprintf(speed_value,sizeof speed_value,"%ld",(long)d->rpm);
        if (d->valid&4) snprintf(voltage,sizeof voltage,"%u",d->mv);
        snprintf(msg,sizeof msg,"BASEFAULTDRIVE run=%lu id=%u fault_ms=%lu flags=%s flags_ms=%lu rpm=%s rpm_ms=%lu bus_mV=%s bus_ms=%lu\r\n",
            (unsigned long)patrol.run_id,(unsigned)f->id,(unsigned long)f->at_ms,flags,(unsigned long)d->flags_ms,
            speed_value,(unsigned long)d->speed_ms,voltage,(unsigned long)d->voltage_ms);
        platform_uart_write(msg);
    }
}
static void finish_run(const char *why,bool ok,bool stop_drives) {
    if (state!=RUN) return;
    if (training.leg && !ok) training_cancel();
    if (mission==ROW220) {
        if (!ok) {
            char msg[148];
            snprintf(msg,sizeof msg,"ROW220 FAULT run=%lu phase=%u why=%s arm=%s mode=%s s=%ld target=%d\r\n",
                     (unsigned long)patrol.run_id,(unsigned)patrol.phase,why,upper_pick_phase(),
                     patrol.open_field?"OPEN":"RIDGES",lroundf(patrol.s),patrol.stop_mm);
            platform_uart_write(msg);
            if (bus.fault) report_base_fault();
            if (patrol.phase==RW_WAIT && patrol.stow_requested) report_stow();
        }
        if (patrol.target_id) row_wire_finish(&row_wire,&row_io,patrol.target_id,RW_HARD_FAULT);
        patrol.phase=ok?RW_DONE:RW_FAULT; patrol.target_id=0;
        patrol.pose_valid=false; row_turn=0; row_forward_command=row_left_command=0.f;
        if (!ok && stop_drives) upper_pick_abort();
    }
    if (recording_row || reverse_leg.active) {
        RowRecord *h=&history[row_number%HISTORY_COUNT];
        if (recording_row) {
            h->row_end=why;
            recording_row=false;
        } else {
            h->back_mm=(int)lroundf(progress);
            h->back_min_right=reverse_leg.min_right ? (int)reverse_leg.min_right : -1;
            h->back_peak=(int)reverse_leg.peak_back;
            h->back_gap=gap_report(&reverse_leg.side);
            if (reverse_leg.min_right) h->back_at_min_mm=reverse_leg.at_min_mm;
            h->back_end=why;
        }
    }
    reason=why;
    complete_run=ok;
    state=stop_drives ? STOPPING : STOPPED;
    speed=0;
    arc.forward=arc.right=0;
    if (stop_drives) base_stop(&bus);
}
static void finish(const char *why,bool ok) {
    finish_run(why,ok,true);
}
static void x5_stop_base(void) {
    training_stop("X5 PICK");
    manual.request=false;
    tracking_still=false;
    finish("X5 PICK",false);
    bus.monitor_stopped=true;
    base_stop(&bus);
}
static void send_x5(const VisionPacket *p) {
    (void)pick_eth_net_send(p);
}
static int16_t telemetry_value(float value) {
    return (int16_t)lroundf(fminf(32767.f,fmaxf(-32768.f,value)));
}
static RowSnapshot row_snapshot(uint32_t now) {
    RowSnapshot s={0};
    if (mission!=ROW220) return s;
    s.run_id=patrol.run_id; s.target_id=patrol.target_id; s.direction=(int8_t)patrol.direction;
    s.right_trigger=row_right_trigger; s.auto_pick_jog=patrol.auto_pick_jog;
    s.servo_enabled=state==RUN && row_right_trigger && !patrol.open_field && !patrol.rolling_pick;
    s.route_mm=patrol.route_mm;
    s.phase=(uint8_t)patrol.phase; s.board_ms=now; s.station_since=patrol.station_since;
    s.pose_valid=patrol.pose_valid && bus.od_fresh && now-bus.od_ms<=bus.c.fresh_ms &&
                 wit_imu_yaw_fresh(&imu,now,200u) && !bus.fault;
    float s_now=patrol.s;
    if (s.pose_valid) s_now+=patrol.velocity*((now-bus.od_ms)*.001f);
    int64_t progress_mm=llroundf(s_now);
    s.s_mm=progress_mm>INT32_MAX ? INT32_MAX : (int32_t)progress_mm;
    s.v_mm_s=telemetry_value(patrol.velocity);
    s.yaw10=telemetry_value(10.f*imu.sample.yaw_deg); return s;
}
static bool row_plan(uint32_t id,int32_t stop) {
    if (mission==ROW220 && patrol.phase==RW_SCOUT) {
        float now_s=patrol.s+patrol.velocity*((row_now-bus.od_ms)*.001f);
        float peak=fmaxf(patrol.velocity,patrol.command);
        if (patrol.open_field ? !arc_row_open_can_stop(&arc.row,stop-now_s,peak) :
                                !row_ridge_can_stop(stop-now_s,peak)) return false;
    }
    bool observed=row_observing(row_now);
    if (state!=RUN || mission!=ROW220 || !row_patrol_plan(&patrol,id,stop)) return false;
    patrol.approach_observed=observed;
    return true;
}
static bool row_retarget(int32_t stop,uint8_t lean_mm) {
    if (lean_mm || patrol.open_field || patrol.fine_count || patrol.yaw_recover ||
        patrol.ridge_wait_since || zero_started ||
        llabs((int64_t)stop-patrol.stop_mm)>12 || llabs((int64_t)stop-patrol.approach_stop_mm)>50)
        return false;
    float s_now=patrol.s+patrol.velocity*((row_now-bus.od_ms)*.001f);
    if (stop!=patrol.stop_mm &&
        (stop<s_now || !row_ridge_can_stop(stop-s_now,fmaxf(patrol.command,patrol.velocity)))) return false;
    patrol.stop_mm=stop;
    return true;
}
static bool row220_ridges_clear(uint32_t now,float yaw,float yaw_cos,float x) {
    NavRange ranges[4];
    rows_laser_snapshot(ranges);
    return row_ridge_body_clear(&patrol,&bus.nav,ranges,now,yaw) &&
           row_patrol_track_ridges(&patrol,&bus.nav,ranges,now,yaw_cos,x);
}
/* One unmatched exposure does not invalidate the last measured corridor.
   Repeated/missing exposures cannot renew either the time or travel bound. */
static bool heading_ridge_coverage(uint32_t now) {
    return patrol.have_line && now-patrol.pair_ms<=bus.nav.range_age_ms &&
           fabsf(patrol.s-patrol.pair_s)<=60.f;
}
static bool row_fine(int32_t stop) {
    float delta=stop-patrol.s;
    if (!patrol.resting || upper_pick_busy() || !upper_pick_stowed() ||
        !row_wheels_still(row_now) || !pick_eth_net_peer() ||
        fabsf(delta)<5.f || fabsf(delta)>30.f || patrol.fine_count>=2u)
        return false;
    float angle=wit_imu_wrap_deg(imu.sample.yaw_deg-yaw0);
    float ca=cosf(angle*.01745329252f);
    if (fabsf(angle)>2.5f || !row220_ridges_clear(row_now,angle,ca,bus.od.x_mm) ||
        row_now-patrol.pair_ms>bus.nav.range_age_ms)
        return false;
    if (!patrol.fine_count) patrol.fine_base=patrol.s;
    if (fabsf(stop-patrol.fine_base)>40.f) return false;
    ++patrol.fine_count;
    patrol.fine_origin=patrol.s; patrol.stop_mm=stop;
    patrol.fine_since=row_now ? row_now : 1u;
    patrol.fine_speed=0.f; patrol.fine_braking=false;
    patrol.phase=RW_APPROACH; patrol.station_since=0;
    patrol.resting=zero_started=false;
    reason="ROW220 FINE ALIGN";
    return true;
}
static bool row_pick(uint8_t mark,uint16_t length_dmm,uint16_t lift_deg,uint32_t now) {
    if (state!=RUN || mission!=ROW220 || !patrol.pose_valid) return false;
    if (patrol.rolling_pick) {
        if ((patrol.phase!=RW_APPROACH && patrol.phase!=RW_STATION) ||
            !upper_pick_start_rolling(mark,length_dmm,lift_deg,now)) return false;
        patrol.resting=false;
        patrol.phase=RW_PICKING;
        return true;
    }
    if (patrol.phase!=RW_STATION || !patrol.resting ||
        !upper_pick_start_row_at(mark,length_dmm,lift_deg,now)) return false;
    patrol.phase=RW_PICKING; return true;
}
static bool row_skip(void) {
    if (state!=RUN || mission!=ROW220 || patrol.fine_since ||
        (patrol.phase!=RW_APPROACH && patrol.phase!=RW_STATION)) return false;
    row_patrol_resume(&patrol,row_now); zero_started=false; reason="ROW220 SCOUT"; return true;
}
static bool row_ready(void) {
    if (state!=RUN || mission!=ROW220 || patrol.phase!=RW_WAIT) return false;
    patrol.vision_ready=true; return true;
}
static X5Feedback x5_feedback(uint32_t now) {
    X5Feedback f={0};
    VisionPacket *p=&f.motion;
    p->seq=now;
    uint32_t age=0;
    bool wheel_moving=false;
    for (unsigned i=0;i<4;++i) {
        uint32_t elapsed=now-bus.speed_ms[i];
        if ((bus.speed_mask&(1u<<i)) && elapsed<=bus.c.fresh_ms && fabsf(bus.speed_rpm[i])>1.f) wheel_moving=true;
        if (elapsed>age) age=elapsed;
    }
    if (bus.speed_mask!=15u) age=UINT32_MAX;
    p->age_ms=(uint16_t)(age>65535u ? 65535u : age);
    if (age<=bus.c.fresh_ms) {
        float k=bus.nav.wheel_diameter*3.14159265f/(4.f*60.f);
        const float *r=bus.speed_rpm;
        p->xyz[0]=telemetry_value(k*(r[NAV_FL]+r[NAV_FR]+r[NAV_RL]+r[NAV_RR]));
        p->xyz[1]=telemetry_value(k*(-r[NAV_FL]+r[NAV_FR]+r[NAV_RL]-r[NAV_RR])*bus.lateral_scale);
        p->status|=2u;
    }
    bool yaw_ok=wit_imu_yaw_fresh(&imu,now,200u);
    bool direct_rate=wit_imu_gyro_fresh(&imu,now,150u);
    float rate=direct_rate ? imu.sample.gyro_z_dps : sampled_yaw_rate;
    if (yaw_ok && (direct_rate || have_yaw_rate)) {
        p->status|=4u;
        p->xyz[2]=telemetry_value(10.f*imu.sample.yaw_deg);
        p->claw[2]=telemetry_value(10.f*rate);
    }
    /* The course odometer is route-relative and stops polling positions while
       braking. Reserved displacement fields stay zero on this board. */
    bool quiet=(p->status&6u)==6u && fabsf(rate)<=2.f && !bus.fault &&
        bus.monitor_stopped && bus.stop_confirmed && !key_raw && !key_held;
    if (!quiet) tracking_still=false;
    else if (!tracking_still) { tracking_still=true; motion_still_ms=now; }
    f.settled=quiet && now-motion_still_ms>=100u;
    f.can_stop=!wheel_cfg.id && upper_ready && !upper_pick_busy() && !upper_pick_fault() &&
        !bus.fault && !pick_port.controller && !key_raw && !key_held;
    /* A local operator has physically fixed the chassis. Report four-wheel
     * validity above independently; no zero wheel velocities are fabricated. */
    uint32_t sample_ms=direct_rate ? imu.sample.gyro_ms : imu.sample.yaw_ms;
    bool base_idle=state==READY && bus.mode==BASE_OFF && !bus.fault && !wheel_moving;
    bool gyro_ok=(p->status&4u) && fabsf(rate)<=2.f &&
        (!x5.current.bench || (int32_t)(sample_ms-x5.opened_ms)>=0);
    bool gyro_still=x5_gyro_still(&bench_gyro,gyro_ok,direct_rate,sample_ms);
    f.can_bench=f.can_stop && base_idle && !bus.monitor_stopped && !manual.request &&
        !key_raw && !key_held && gyro_still;
    if (x5.current.bench) f.settled=base_idle && gyro_still && !key_raw && !key_held;
    return f;
}
static void eth_packet(const VisionPacket *frame,uint32_t arrival,uint32_t now) {
    VisionPacket p=*frame;
    uint32_t lag=now-arrival;
    p.age_ms=(uint16_t)(lag>=65535u-p.age_ms ? 65535u : lag+p.age_ms);
    row_now=now;
    RowSnapshot rs=row_snapshot(now);
    if (p.op==V_ROW_OBSERVE_RIGHT || p.op==V_ROW_CLEAR_RIGHT) {
        /* seq is the frame exposure time in the board clock, not a target id.
           A fresh sighting only selects the existing slower scout speed. */
        if (state==RUN && mission==ROW220 && rs.pose_valid && rs.right_trigger &&
            rs.phase==RW_SCOUT && !rs.target_id && rs.run_id==p.job && p.seq && p.age_ms<=500u &&
            now-p.seq<=500u && (int32_t)(p.seq-patrol.since)>=0 &&
            (!patrol.observation_ms || (int32_t)(p.seq-patrol.observation_ms)>0) && !p.side && !p.status &&
            !p.xyz[0] && !p.xyz[1] && !p.xyz[2] && !p.claw[0] && !p.claw[1] && !p.claw[2]) {
            if (p.op==V_ROW_OBSERVE_RIGHT) {
                patrol.observation_ms=p.seq;
                patrol.clear_ms=0; patrol.confirmed_clear=false;
            } else if (!patrol.open_field && !row_observing(now) &&
                       (!patrol.clear_ms || (int32_t)(p.seq-patrol.clear_ms)>0)) {
                patrol.confirmed_clear=patrol.clear_ms && p.seq-patrol.clear_ms<=900u;
                patrol.clear_ms=p.seq;
            }
        }
        return;
    }
    if (row_wire_request(&row_wire,&row_io,&rs,&p)) return;
    /* Route owns the base and the active arm. Legacy STOP/PICK is independent. */
    if ((mission==ROW220 || mission==BASE_JOG) && (state==RUN || state==STOPPING) && p.op!=V_JOB_QUERY) return;
    X5Feedback f=x5_feedback(now);
    /* Reject an image captured before confirmed stillness, even if delivered
       after STOPPED. Keep duplicate receipt recovery independent of freshness. */
    uint32_t settled_ms=(x5.current.bench ? bench_gyro.since : motion_still_ms)+100u;
    if (p.op==V_PC_PICK && f.settled && p.age_ms>now-settled_ms) f.settled=false;
    bool was_bench=x5.current.bench;
    x5_request(&x5,&x5_io,&p,&f,now);
    if (!was_bench && x5.current.bench) bench_gyro.tracking=false;
}
static void eth_disconnected(void) {
    if (state==RUN && mission==ROW220) finish("ROW220 LINK",false);
    /* Release a pending stop reservation. A submitted pick remains under
     * the local arm state machine, with the chassis interlocked until return. */
    x5_station_abort(&x5,&x5_io);
}
void app_x5_eth_poll(uint32_t now) {
    pick_eth_net_poll(now,eth_packet,eth_disconnected);
}
static void report(uint32_t now) {
    NavRange r[4];
    char msg[352];
    if (mission==BASE_JOG) {
        char end[26]="";
        if (state==DONE || state==STOPPED)
            snprintf(end,sizeof end," end_ms=%lu",(unsigned long)jog_end_ms);
        const char *metadata=(state==DONE || state==STOPPED) && trace_leg.run==patrol.run_id ? trace_leg.terminal : "";
        snprintf(msg,sizeof msg,"ROWJOG %s dir=%s s=%ld goal=%d raw_mm=%ld scale_milli=%ld run=%lu ms=%lu start_ms=%lu%s%s why=%s rev=" ROUTE_REV "\r\n",
                 states[state],patrol.direction>0?"LEFT":patrol.direction<0?"RIGHT":"FORWARD",
                 lroundf(patrol.s),patrol.stop_mm,lroundf(patrol.direction?patrol.direction*bus.raw_y_mm:bus.od.x_mm),
                 lroundf(1000.f*bus.lateral_scale),(unsigned long)patrol.run_id,(unsigned long)now,
                 (unsigned long)patrol.since,end,metadata,reason);
        platform_uart_write(msg); return;
    }
    if (mission==ROW220) {
        snprintf(msg,sizeof msg,"ROW220 %s run=%lu phase=%u dir=%d s=%d goal=%d target=%lu why=%s mode=%s rev=" ROUTE_REV " raw_mm=%ld scale_milli=%ld\r\n",
                 states[state],(unsigned long)patrol.run_id,(unsigned)patrol.phase,patrol.direction,
                  (int)lroundf(patrol.s),patrol.route_mm,(unsigned long)patrol.target_id,reason,patrol.open_field?"OPEN":"RIDGES",
                 patrol.phase==RW_WAIT?0L:lroundf(patrol.direction*bus.raw_y_mm),lroundf(1000.f*selected_scale(patrol.direction)));
        platform_uart_write(msg); return;
    }
    rows_laser_snapshot(r);
    int mm[4];
    for (unsigned i=0;i<4;++i) mm[i]=hit(&r[i],now)?(int)r[i].mm:-1;
    if (mission==SHUTTLE) {
        snprintf(msg,sizeof msg,"SH %s leg=%u dir=%d cmd=%d v=%d f=%d yaw=%d FBLR=%d/%d/%d/%d why=%s rev=" ROUTE_REV "\r\n",
            states[state],trial.leg,trial.dir,state==RUN?(int)trial.sent:0,state==RUN?(int)trial.vel:0,state==RUN?(int)trial.fwd:0,
            (int)lroundf(100*yaw_error),mm[0],mm[1],mm[2],mm[3],reason);
        platform_uart_write(msg); return;
    }
    if (reverse_leg.active) {
        snprintf(msg,sizeof msg,"REVERSE700 %s %s phase=3 row_mm=%d back_mm=%d target=%d cmdBack=%d cmdLeft=%d yaw_cdeg=%d rear=%d right=%d rev=" ROUTE_REV "\r\n",
            states[state],reason,reverse_leg.row_mm,(int)lroundf(progress),REVERSE_MM,(int)speed,
            (int)reverse_leg.left_cmd,(int)(100*yaw_error),mm[NAV_REAR],mm[NAV_RIGHT]);
        platform_uart_write(msg); return;
    }
    if (mission==RIGHT_ONLY || mission==ARC_FIRST || right_wall_leg() || (mission==FULL_COURSE && step==1)) {
        snprintf(msg,sizeof msg,"ARC110 %s %s phase=%u mm=%d cmdF=%d cmdR=%d peakF=%d peakR=%d exitF=%d yaw_cdeg=%d F/B/L/R=%d/%d/%d/%d encF/R=%d/%d exitR=%d center=%d t=%lu rev=" ROUTE_REV "\r\n",
            states[state],reason,arc.phase,(int)progress,(int)arc.forward,(int)arc.right,(int)arc.peak_f,(int)arc.peak_r,
            arc.exit_front,(int)(100*yaw_error),mm[0],mm[1],mm[2],mm[3],(int)arc.measured_f,(int)arc.measured_r,arc.exit_right_speed,
            (int)arc.row.gap_mm,(unsigned long)(state==READY ? 0u : now-test_start_ms));
        platform_uart_write(msg); return;
    }
    if (mission==STRAIGHT_ONLY) {
        snprintf(msg,sizeof msg,"STRAIGHT75 %s %s mm=%d cmd=%d enc=%d peak=%d right_cmd=%d yaw_cdeg=%d F/L/R=%d/%d/%d minL=%d profile=550/700/800 rev=" ROUTE_REV " idle=%X brakes=%u\r\n",
            states[state],reason,(int)progress,(int)speed,(int)straight.wheel_speed,(int)straight.peak,
            (int)straight.right,(int)(100*yaw_error),mm[NAV_FRONT],mm[NAV_LEFT],mm[NAV_RIGHT],straight.min_left,
            (unsigned)rows_laser_stopped_mask(),straight.brakes);
        platform_uart_write(msg); return;
    }
    snprintf(msg,sizeof msg,"COURSE6 %s %s step=%u/%u lane=%u complete=%u phase=%s along=%d/%d cross=%d v=%d yaw_cdeg=%d F/B/L/R=%d/%d/%d/%d entry=" ENTRY_REV "\r\n",
        states[state],reason,step,N_POINTS-1,path[step].lane,completed,kinds[path[step].kind],
        (int)progress,(int)target,(int)cross_error,(int)speed,(int)(100*yaw_error),mm[0],mm[1],mm[2],mm[3]);
    platform_uart_write(msg);
}
static void begin_step(unsigned next,const NavInput *in) {
    step=next;
    float df=(float)(path[next].y-path[next-1].y);
    float dl=(float)(path[next-1].x-path[next].x);
    length=target=fabsf(df)+fabsf(dl);
    front_dir=df/length;
    left_dir=dl/length;
    face=df>0 ? NAV_FRONT : df<0 ? NAV_REAR : dl>0 ? NAV_LEFT : NAV_RIGHT;
    inner=path[next].x<1500 ? NAV_RIGHT : NAV_LEFT;
    origin_f=in->x_mm; origin_l=in->y_mm;
    speed=progress=cross_error=0;
    memset(&wall,0,sizeof wall);
    memset(&entry,0,sizeof entry);
    entry.stamp=in->now_ms;
    memset(&opening,0,sizeof opening);
    memset(flank,0,sizeof flank);
    flank[0].stamp=flank[1].stamp=in->now_ms;
    wall.stamp=opening.stamp=in->now_ms;
    settled=zero_started=false;
    reason="TRAVEL";
    if (right_wall_leg()) {
        arc.phase=2;
        ++row_number;
        history[row_number%HISTORY_COUNT]=(RowRecord){.number=row_number,.back_min_right=-1,.back_at_min_mm=-1,.start_ms=in->now_ms,
            .entry_ms=mission==ARC_FIRST ? in->now_ms-test_start_ms : 0,
            .entry_forward=entry_exit_mm_s,.entry_right=arc.exit_right_speed};
        if (mission==ARC_FIRST)
            history[row_number%HISTORY_COUNT].entry_gap=gap_report(&straight.side);
        recording_row=true;
        arc.peak_r=0;
        row_turn=0;
        memset(&row_diag,0,sizeof row_diag);
        arc_row_begin(&arc.row,0,in->x_mm);
        arc.row.rolling_exit=mission!=FULL_COURSE;
        arc.row.mapped_start=next==2 && mission!=RIGHT_ONLY;
        rows_laser_set_mask(ROW_LASERS);
    }
}
static void record_step(const NavRange *ray,uint32_t now) {
    logbook[records].step=step;
    logbook[records].travel=(int)progress;
    logbook[records++].ray=hit(ray,now)?(int)ray->mm:-1;
}
static void begin_trial_leg(uint32_t now,int dir,float forward,float left) {
    ++trial.leg;
    trial.dir=dir; trial.started_ms=now; trial.align_ms=trial.front_stamp=0; trial.front_hits=0;
    trial.start_x=forward; trial.start_y=left;
    trial.stats=(LegStats){0};
    trial.sent=0.f;
    arc_row_begin(&arc.row,0,forward);
    arc.row.travel_left=dir<0;
    arc.row.slip=shuttle_slip_prior(arc.row.travel_left);
    arc.row.normal_bias=trial.bias[dir>0];
    arc.row.shuttle=true; arc.row.rolling_exit=true; arc.row.align_front=true;
    reason="SHUTTLE";
}
static void print_leg(const TrialResult *r) {
    if (!r->seq) return;
    char s[168];
    snprintf(s,sizeof s,"LEG %u d=%d ms=%u v=%u sd=%u f=%u y=%u x=%u low=%u revs=%u hold=%u wall=%d front=%d mae=%d\r\n",
        r->seq,r->dir,r->ms,r->mean,r->jitter,r->normal,r->yaw,r->cross,r->lows,r->turns,r->holds,r->wall,r->end_front,r->front_mae);
    platform_uart_write(s);
}
static void print_metrics(const TrialResult *r) {
    if (!r->seq) return;
    char s[148];
    snprintf(s,sizeof s,"MET %u yr=%u n=%u dv=%u pairs=%u bal=%u ey=%d wheel=%u\r\n",
        r->seq,r->yaw_rms,r->body_samples,r->rough,r->pairs,r->balance,r->end_yaw,r->stop_wheel);
    platform_uart_write(s);
}
static void start(uint32_t now,CourseRoute requested) {
    if (training.active) { platform_uart_write("ROWTRAIN REFUSED session owns chassis\r\n"); return; }
    if (!fw_sync_ready()) { platform_uart_write("ROWTRAIN REFUSED firmware sync\r\n"); return; }
    if (x5_bench_locked(&x5) || x5.current.job || bus.monitor_stopped || upper_pick_busy() || (upper_ready && upper_pick_fault())) {
        manual.request=false;
        return;
    }
    if (pick_port.controller) {platform_uart_write("PICK station attached\r\n");return;}
    if (state==RUN || state==STOPPING) return;
    if (key_raw || key_held) return;
    if (bus.mode==BASE_FAULT && bus.stop_confirmed) {
        if (!base_fault_ready(&bus,now)) return;
        BaseConfig c=bus.c;
        NavConfig n=bus.nav;
        base_init(&bus,&c,&n);
    }
    if (!base_start(&bus,0)) return;
    row_wheels.ready=false;
    mission=requested;
    memset(&arc,0,sizeof arc);
    memset(&reverse_leg,0,sizeof reverse_leg);
    arc_entry_begin(&arc.entry);
    bool approach=mission==ARC_FIRST || mission==FULL_COURSE;
    rows_laser_set_mask(mission==RIGHT_ONLY ? ROW_LASERS : (mission==STRAIGHT_ONLY || approach ? STRAIGHT_LASERS : ALL_LASERS));

    arc.exit_front=-1;
    memset(&straight,0,sizeof straight);
    straight.stamp=now;
    straight.min_left=-1;
    test_start_ms=now;
    bus.od.x_mm=bus.od.y_mm=0;
    completed=records=dump_index=dump_end=0;
    entry_peak_mm_s=entry_exit_mm_s=0;
    trim=yaw_error=row_turn=0;
    have_yaw=wit_imu_yaw_fresh(&imu,now,300);
    memset(&heading,0,sizeof heading);
    if (have_yaw) yaw0=imu.sample.yaw_deg;
    state=RUN;
    NavInput at_start={0};
    at_start.now_ms=now;
    begin_step(mission==RIGHT_ONLY ? 2 : 1,&at_start);
    if (mission==SHUTTLE) {
        memset(&trial,0,sizeof trial);
        if (trial_reference_cdeg!=36000 && have_yaw) yaw0=.01f*trial_reference_cdeg;
        trial.lease_ms=now;
        begin_trial_leg(now,1,0,0);
    }
    if (mission==RIGHT_ONLY) reason="RIGHT ONLY";
    report(now);
}
static bool known_wheels_still(uint32_t now) {
    for (unsigned w=0;w<4;++w)
        if ((bus.speed_mask&(1u<<w)) && (now-bus.speed_ms[w]>bus.c.fresh_ms || fabsf(bus.speed_rpm[w])>1.f)) return false;
    return true;
}
static bool row_wheels_still(uint32_t now) {
    return bus.speed_mask==15u && known_wheels_still(now);
}
static void cfg_end(const char *result,uint32_t now) {
    char reply[80];
    if (wheel_cfg.torque_ma) {
        bool cancelled=!strcmp(result,"CANCELLED");
        bool ok=!strcmp(result,"VERIFIED") || !strcmp(result,"ALREADY");
        wheel_cfg.torque_failed|=!ok;
        snprintf(reply,sizeof reply,"ROWTORQUE id=%u mA=%u result=%s\r\n",
                 wheel_cfg.id,wheel_cfg.readback_ma,result);
        platform_uart_write(reply);
        if (cancelled) {
            for (unsigned id=wheel_cfg.id+1;id<=4;++id) {
                snprintf(reply,sizeof reply,"ROWTORQUE id=%u mA=0 result=CANCELLED\r\n",id);
                platform_uart_write(reply);
            }
        } else if (wheel_cfg.id<4) {
            ++wheel_cfg.id;
            wheel_cfg.phase=CFG_READ;
            wheel_cfg.since=now;
            wheel_cfg.ack=0;
            wheel_cfg.readback_ma=0;
            return;
        }
        snprintf(reply,sizeof reply,"ROWTORQUE DONE ma=%u ok=%u\r\n",
                 wheel_cfg.torque_ma,(unsigned)!wheel_cfg.torque_failed);
        wheel_cfg.id=0;
        platform_uart_write(reply);
        return;
    }
    snprintf(reply,sizeof reply,"ROWCFG id=%u result=%s\r\n",wheel_cfg.id,result);
    wheel_cfg.id=0;
    platform_uart_write(reply);
}
static void cfg_raw(const char *label) {
    static const char hex[]="0123456789ABCDEF";
    unsigned len=wheel_cfg.cfg_len ? wheel_cfg.cfg_len : CFG_LEN;
    char raw[2*CFG_MAX_LEN+1],reply[120];
    for (unsigned i=0;i<len;++i) {
        raw[2*i]=hex[wheel_cfg.data[i]>>4]; raw[2*i+1]=hex[wheel_cfg.data[i]&15u];
    }
    raw[2*len]=0;
    snprintf(reply,sizeof reply,"ROWCFG id=%u %s raw=%s\r\n",wheel_cfg.id,label,raw);
    platform_uart_write(reply);
}
static void cfg_start(uint32_t now,const char *arg,bool disable) {
    if (arg[0]<'1' || arg[0]>'4' || arg[1]) {
        platform_uart_write("ROWCFG result=INVALID_ID\r\n"); return;
    }
    if (fw_sync.id || power_read.id || !power_idle() || manual.request || inspect_pending ||
        pick_port.controller || upper_pick_busy() || key_raw || key_held ||
        (disable && !row_wheels_still(now))) {
        platform_uart_write("ROWCFG result=BUSY\r\n"); return;
    }
    memset(&wheel_cfg,0,sizeof wheel_cfg);
    wheel_cfg.id=(uint8_t)(arg[0]-'0'); wheel_cfg.disable=disable;
    wheel_cfg.since=now; wheel_cfg.phase=CFG_READ;
}
static void torque_start(uint32_t now,const char *arg) {
    char *end;
    long value=strtol(arg,&end,10);
    if (*arg<'0' || *arg>'9' || *end || value<WHEEL_TORQUE_MIN_MA || value>WHEEL_TORQUE_MAX_MA) {
        platform_uart_write("ROWTORQUE REFUSED RANGE\r\n");
        return;
    }
    if (fw_sync.id || wheel_cfg.id || power_read.id || training.active || !power_idle() || manual.request ||
        inspect_pending || pick_port.controller || upper_pick_busy() || key_raw || key_held ||
        !row_wheels_still(now)) {
        platform_uart_write("ROWTORQUE REFUSED BUSY_OR_FEEDBACK\r\n");
        return;
    }
    memset(&wheel_cfg,0,sizeof wheel_cfg);
    wheel_cfg.id=1;
    wheel_cfg.torque_ma=(uint16_t)value;
    wheel_cfg.since=now;
    wheel_cfg.phase=CFG_READ;
    char reply[48];
    snprintf(reply,sizeof reply,"ROWTORQUE READ ma=%u\r\n",wheel_cfg.torque_ma);
    platform_uart_write(reply);
}
static bool cfg_receive(const mc_frame_t *f) {
    if (!wheel_cfg.id || (f->id>>8)!=wheel_cfg.id || !f->dlc) return false;
    if (wheel_cfg.phase==CFG_ACK && f->data[0]==(wheel_cfg.torque_ma ? 0x45 : 0x48)) {
        if (!(f->id&255u) && f->dlc==3 && f->data[2]==0x6b)
            wheel_cfg.ack=f->data[1];
        return true;
    }
    if ((wheel_cfg.phase!=CFG_READING && wheel_cfg.phase!=CFG_VERIFYING) || f->data[0]!=0x42)
        return false;
    if (wheel_cfg.complete || wheel_cfg.malformed) return true;
    unsigned part=f->id&255u;
    if (part==0u) {
        if (f->dlc!=8u || (f->data[1]!=0x21u && f->data[1]!=0x25u)) {
            wheel_cfg.malformed=true; return true;
        }
        wheel_cfg.cfg_len=f->data[1]==0x25u ? CFG_X_LEN : CFG_LEN;
    }
    unsigned last_dlc=(wheel_cfg.cfg_len==CFG_X_LEN) ? 8u : 4u;
    if (part!=wheel_cfg.part || part>4u || f->dlc!=(part==4u ? last_dlc : 8u)) {
        wheel_cfg.malformed=true; return true;
    }
    memcpy(wheel_cfg.data+part*7u,f->data+1,f->dlc-1);
    wheel_cfg.complete=++wheel_cfg.part==5u;
    return true;
}
static void cfg_received(uint32_t now) {
    uint8_t *d=wheel_cfg.data;
    unsigned len=wheel_cfg.cfg_len;
    bool is_x=len==CFG_X_LEN;
    bool valid=is_x ? (d[0]==0x25 && d[1]==0x18 && d[CFG_X_LEN-1]==0x6b && d[25]<=2)
                    : (d[0]==0x21 && d[1]==0x15 && d[CFG_ADDRESS]==wheel_cfg.id && d[CFG_LEN-1]==0x6b && d[CFG_STALL]<=2);
    if (!valid) { cfg_end("FORMAT",now); return; }
    unsigned cur_off=is_x ? 14u : CFG_CURRENT;
    unsigned stall_off=is_x ? 25u : CFG_STALL;
    if (wheel_cfg.torque_ma) {
        uint16_t reported=(uint16_t)(256u*d[cur_off]+d[cur_off+1]);
        if (wheel_cfg.phase==CFG_VERIFYING) {
            wheel_cfg.readback_ma=reported;
            wheel_cfg.before[cur_off]=(uint8_t)(wheel_cfg.torque_ma>>8);
            wheel_cfg.before[cur_off+1]=(uint8_t)wheel_cfg.torque_ma;
            if (memcmp(wheel_cfg.before,d,len)) cfg_end("MISMATCH",now);
            else if (wheel_cfg.ack && wheel_cfg.ack!=2) cfg_end("ACK_REJECTED",now);
            else cfg_end("VERIFIED",now);
        } else if (reported==wheel_cfg.torque_ma) {
            wheel_cfg.readback_ma=reported;
            cfg_end("ALREADY",now);
        } else {
            memcpy(wheel_cfg.before,d,len);
            wheel_cfg.phase=CFG_WRITE;
            wheel_cfg.since=now;
        }
        return;
    }
    if (wheel_cfg.phase==CFG_VERIFYING) {
        cfg_raw("AFTER");
        wheel_cfg.before[stall_off]=0;
        if (memcmp(wheel_cfg.before,d,len)) cfg_end("MISMATCH",now);
        else if (wheel_cfg.ack && wheel_cfg.ack!=2) cfg_end("ACK_REJECTED",now);
        else cfg_end("VERIFIED",now);
        return;
    }
    cfg_raw("BEFORE");
    if (!wheel_cfg.disable) { cfg_end("READ",now); return; }
    if (!d[stall_off]) { cfg_end("ALREADY_OFF",now); return; }
    if (is_x ? (d[10] || d[11]) : (d[9] || (d[2]!=0x19 && d[2]!=0x32))) { cfg_end("FORMAT",now); return; }
    if (!row_wheels_still(now)) { cfg_end("WHEEL_FEEDBACK",now); return; }
    memcpy(wheel_cfg.before,d,len);
    d[0]=0xd1; d[1]=1;
    if (!is_x) d[CFG_ADDRESS]=0;
    d[stall_off]=0;
    wheel_cfg.part=0; wheel_cfg.phase=CFG_WRITE; wheel_cfg.since=now;
}
static void cfg_poll(uint32_t now) {
    if (!wheel_cfg.id) return;
    if (!power_idle()) { cfg_end("CANCELLED",now); return; }
    uint32_t elapsed=now-wheel_cfg.since;
    ConfigPhase phase=wheel_cfg.phase;
    if (phase==CFG_READING || phase==CFG_VERIFYING) {
        if (wheel_cfg.malformed) cfg_end("FORMAT",now);
        else if (wheel_cfg.complete) cfg_received(now);
        else if (elapsed>=300u) cfg_end(phase==CFG_VERIFYING?"VERIFY_TIMEOUT":"READ_TIMEOUT",now);
        return;
    }
    if (phase==CFG_ACK) {
        /* Always query the actual settings after a completed write, even
           if the ACK was lost. Never replay the flash write on timeout. */
        if ((wheel_cfg.ack && elapsed>=25u) || elapsed>=300u) {
            wheel_cfg.phase=CFG_VERIFY; wheel_cfg.since=now;
        }
        return;
    }
    if (elapsed>=300u) { cfg_end("TX_TIMEOUT",now); return; }
    mc_frame_t f={0}; f.id=(uint32_t)wheel_cfg.id<<8;
    if (phase==CFG_WRITE && wheel_cfg.torque_ma) {
        /* 0x45 0x66 with Save=1 persists the current limit in drive flash
           (only written when readback differs from the requested value). */
        f.dlc=6; f.data[0]=0x45; f.data[1]=0x66; f.data[2]=1;
        f.data[3]=(uint8_t)(wheel_cfg.torque_ma>>8);
        f.data[4]=(uint8_t)wheel_cfg.torque_ma;
        f.data[5]=0x6b;
        if (platform_can_send(NULL,&f)) {
            wheel_cfg.phase=CFG_ACK;
            wheel_cfg.since=now;
        }
    } else if (phase==CFG_WRITE) {
        unsigned offset=wheel_cfg.part*7u;
        f.id|=wheel_cfg.part; f.data[0]=0x48;
        f.dlc=(wheel_cfg.part==4u && wheel_cfg.cfg_len==CFG_LEN) ? 4u : 8u;
        memcpy(f.data+1,wheel_cfg.data+offset,f.dlc-1);
        if (platform_can_send(NULL,&f) && ++wheel_cfg.part==5u) {
            wheel_cfg.phase=CFG_ACK; wheel_cfg.since=now;
        }
    } else {
        f.dlc=3; f.data[0]=0x42; f.data[1]=0x6c; f.data[2]=0x6b;
        if (platform_can_send(NULL,&f)) {
            wheel_cfg.phase=phase==CFG_READ?CFG_READING:CFG_VERIFYING;
            wheel_cfg.since=now; wheel_cfg.part=0; wheel_cfg.complete=wheel_cfg.malformed=false;
        }
    }
}
static bool cold_key_idle(uint32_t now) {
    return fw_sync_ready() && state==READY && bus.mode==BASE_OFF && !bus.fault && !bus.monitor_stopped &&
           upper_ready && !upper_pick_busy() && !upper_pick_fault() && !inspect_pending &&
           !manual.request && !x5.current.job && !x5_bench_locked(&x5) && !pick_port.controller &&
           known_wheels_still(now) && (!imu.sample.yaw_valid || wit_imu_yaw_fresh(&imu,now,200u));
}
static void report_first_feedback(const char *status) {
    char msg[122];
    snprintf(msg,sizeof msg,"ROW220 KEY %s missing_IMU=%u missing_FL_FR_RL_RR=%u/%u/%u/%u\r\n",
             status,(unsigned)!imu.sample.yaw_valid,(unsigned)!(bus.speed_mask&1u),
             (unsigned)!(bus.speed_mask&2u),(unsigned)!(bus.speed_mask&4u),(unsigned)!(bus.speed_mask&8u));
    platform_uart_write(msg);
}
static void start_row220_route(uint32_t now,int direction,bool k1_trigger,bool open_field,const RowPatrol *jog) {
    if (training.active) { platform_uart_write("ROWTRAIN REFUSED session owns chassis\r\n"); return; }
    if (!fw_sync_ready()) { platform_uart_write("ROWTRAIN REFUSED firmware sync\r\n"); return; }
    if ((state==RUN || state==STOPPING) || x5.current.job ||
        x5_bench_locked(&x5) || pick_port.controller || !upper_ready || upper_pick_busy() ||
        (!k1_trigger && (key_raw || key_held)) || !wit_imu_yaw_fresh(&imu,now,200u)) {
        platform_uart_write("ROW220 REFUSED check state, IMU, wheels and arm\r\n"); return;
    }
    if (bus.mode==BASE_FAULT && bus.stop_confirmed) {
        if (!base_fault_ready(&bus,now)) {
            platform_uart_write("ROW220 REFUSED wheel drive protection or no fresh stationary feedback\r\n");
            return;
        }
        BaseConfig c=bus.c; NavConfig n=bus.nav;
        base_init(&bus,&c,&n); /* Explicit retry after the four stop confirmations. */
    } else if (bus.mode!=BASE_OFF || bus.fault || !row_wheels_still(now)) {
        platform_uart_write("ROW220 REFUSED fresh zero speeds on four wheels required\r\n"); return;
    }
    if (!upper_pick_rearm_stow()) {
        platform_uart_write("ROW220 REFUSED upper arm fault\r\n"); return;
    }
    row_patrol_init(&patrol,direction,now);
    patrol.open_field=open_field;
    patrol.rolling_pick=row_rolling_pick_selected;
    if (jog) {
        patrol.auto_pick_jog=true;
        patrol.stop_mm=patrol.route_mm=jog->stop_mm;
        patrol.jog_speed_limit_mm_s=jog->jog_speed_limit_mm_s;
        patrol.rear_extension_mm=jog->rear_extension_mm;
        patrol.rear_reserve_mm=jog->rear_reserve_mm;
    }
    memset(&jog_load,0,sizeof jog_load);
    row_forward_command=row_left_command=row_forward_feedback=0.f;
    row_right_trigger=k1_trigger;
    mission=ROW220; state=RUN; reason="ROW220 WAIT X5/STOW";
    manual.request=false; recording_row=false; reverse_leg.active=false;
    have_yaw=true; yaw0=imu.sample.yaw_deg; yaw_error=trim=row_turn=speed=0.f;
    memset(&heading,0,sizeof heading);
    reset_wheel_smoother();
    control_ms=now; zero_started=false; jog_zero_since=0; row_wheels.ready=false;
    uint8_t side_bit=(uint8_t)(1u<<(direction>0 ? NAV_LEFT : NAV_RIGHT));
    rows_laser_set_mask(open_field ? side_bit : (uint8_t)((1u<<NAV_FRONT)|(1u<<NAV_REAR)|side_bit));
    report(now);
}
static void start_row220(uint32_t now,int direction,bool k1_trigger,bool open_field) {
    start_row220_route(now,direction,k1_trigger,open_field,NULL);
}
static void lateral_calibration(const char *args,uint32_t now) {
    if (*args) {
        if (training.active) { platform_uart_write("ROWSCALE REFUSED training active\r\n"); return; }
        char *end; int side;
        if (!strncmp(args," right ",7)) {side=0; args+=7;}
        else if (!strncmp(args," left ",6)) {side=1; args+=6;}
        else {platform_uart_write("ROWSCALE REFUSED specify left/right raw_mm ground_mm\r\n");return;}
        long raw=strtol(args,&end,10);
        if (end==args || *end!=' ' || raw<1 || raw>100000) {platform_uart_write("ROWSCALE REFUSED raw_mm\r\n");return;}
        args=end+1;
        long ground=strtol(args,&end,10);
        if (end==args || *end || ground<1 || ground>100000) {platform_uart_write("ROWSCALE REFUSED ground_mm\r\n");return;}
        long factor=(ground*1000L+raw/2)/raw;
        if (factor<250 || factor>2000) {platform_uart_write("ROWSCALE REFUSED ratio\r\n");return;}
        if (!fw_sync_ready()) { platform_uart_write("ROWJOG REFUSED firmware sync\r\n"); return; }
    if (state==RUN || state==STOPPING || first_feedback_pending || key_raw || key_held ||
            manual.request || bus.mode!=BASE_OFF || !row_wheels_still(now) || x5.current.job ||
            x5_bench_locked(&x5) || upper_pick_busy() || pick_port.controller) {
            platform_uart_write("ROWSCALE REFUSED busy\r\n");return;
        }
        if ((unsigned)factor!=lateral_milli[side]) {
            unsigned right=side ? lateral_milli[0] : (unsigned)factor;
            unsigned left=side ? (unsigned)factor : lateral_milli[1];
            if (!platform_progress_save((0x16u<<27)|(left<<12)|right)) {
                platform_uart_write("ROWSCALE REFUSED could not save\r\n");return;
            }
            lateral_milli[side]=(uint16_t)factor;
        }
    }
    char msg[90];
    snprintf(msg,sizeof msg,"ROWSCALE left_milli=%u right_milli=%u forward_milli=1000\r\n",
             (unsigned)lateral_milli[1],(unsigned)lateral_milli[0]);
    platform_uart_write(msg);
}
static bool jog_heading_fresh(uint32_t now) {
    return wit_imu_yaw_fresh(&imu,now,120u) &&
           (wit_imu_gyro_fresh(&imu,now,120u) || have_yaw_rate);
}
/* Both distances use the projected bumpers, measured from a pair of
   near-simultaneous optical hits. Positive front-minus-rear needs forward motion. */
enum {PAIR_GOOD,PAIR_LOST,PAIR_SKEW,PAIR_WIDTH};
static unsigned train_observation(const NavRange ray[4],uint32_t now,float yaw,int overhang,float gaps[2]) {
    float a=yaw*.01745329252f, ca=cosf(a), side=.5f*bus.nav.body_width*fabsf(sinf(a));
    float width=0.f,half=.5f*bus.nav.body_length;
    unsigned valid=0;
    for (unsigned i=0;i<2;++i) {
        if (ray[i].kind!=NAV_HIT || !(ray[i].mm>0.f) || now-ray[i].stamp_ms>bus.nav.range_age_ms) {
            gaps[i]=NAN;continue;
        }
        float face=(ray[i].mm+bus.nav.sensor_offset[i])*ca;
        width+=face;++valid;
        float extent=i==NAV_FRONT?half:fmaxf(half,bus.nav.sensor_offset[NAV_REAR]+overhang);
        gaps[i]=face-extent*ca-side;
    }
    if(valid!=2u)return PAIR_LOST;
    int32_t skew=(int32_t)(ray[0].stamp_ms-ray[1].stamp_ms);
    if (fabsf(width-400.f)>45.f) return PAIR_WIDTH;
    return skew>100 || skew< -100 ? PAIR_SKEW : PAIR_GOOD;
}
static bool training_gaps(uint32_t now,float yaw,int overhang,float *front,float *rear) {
    float gaps[2];NavRange ray[4];rows_laser_snapshot(ray);
    if(train_observation(ray,now,yaw,overhang,gaps)!=PAIR_GOOD)return false;
    *front=gaps[0];*rear=gaps[1];
    return true;
}
static bool departure_window(float yaw,float diff) {
    return fabsf(yaw)<=.80f && fabsf(diff-training.reference_diff)<=12.f;
}
/* Read one retained window per request so a wireless link never has to
   drain a complete startup trace ahead of a new control action. */
static void report_start_window(const char *index) {
    char *end;
    unsigned long i=strtoul(index,&end,10);
    if (!*index || *end || i>=jog_traction_log.count) {
        platform_uart_write("JOGTRACK END\r\n");return;
    }
    const JogTractionWindow *w=&jog_traction_log.windows[i];
    char msg[236];
    snprintf(msg,sizeof msg,"JOGTRACK run=%lu i=%lu ms=%lu dt=%u pass=%u body=%u ds10=%d dx10=%d req10=%d/%d/%d/%d rpm10=%d/%d/%d/%d demand10=%d/%d/%d/%d match10=%d/%d/%d/%d support=%u/%u/%u/%u\r\n",
             (unsigned long)jog_traction_log.run,i,(unsigned long)w->ms,w->dt_ms,w->pass_mask,w->body_ok,
             w->side10,w->forward10,w->order10[0],w->order10[1],w->order10[2],w->order10[3],
             w->measured10[0],w->measured10[1],w->measured10[2],w->measured10[3],
             w->demand10[0],w->demand10[1],w->demand10[2],w->demand10[3],
             w->matched10[0],w->matched10[1],w->matched10[2],w->matched10[3],
             w->support_ms[0],w->support_ms[1],w->support_ms[2],w->support_ms[3]);
    platform_uart_write(msg);
}
/* All quantities share one board timestamp. Retain urgent console capacity
   when a radio is lossy; a missing scoring frame must not delay motion. */
static void report_training_trace(uint32_t now) {
    NavRange rays[4]; rows_laser_snapshot(rays);
    bool yaw_ok=wit_imu_yaw_fresh(&imu,now,120u);
    float yaw=wit_imu_wrap_deg(imu.sample.yaw_deg-trace_leg.reference);
    float gaps[2]={NAN,NAN};
    bool paired=yaw_ok && train_observation(rays,now,yaw,jog_rear_overhang_mm,gaps)==PAIR_GOOD;
    bool wheels=bus.speed_mask==15u;
    for (unsigned i=0;i<4;++i)
        if (now-bus.speed_ms[i]>bus.c.fresh_ms) wheels=false;
    const float *rpm=bus.speed_rpm;
    float k=bus.nav.wheel_diameter*3.14159265f/(4.f*60.f);
    float left=k*(-rpm[NAV_FL]+rpm[NAV_FR]+rpm[NAV_RL]-rpm[NAV_RR])*bus.lateral_scale;
    float forward=k*(rpm[NAV_FL]+rpm[NAV_FR]+rpm[NAV_RL]+rpm[NAV_RR]);
    float radians=yaw*.01745329252f;
    float along=patrol.direction*(cosf(radians)*left+sinf(radians)*forward);
    unsigned valid=(yaw_ok?1u:0u)|(paired?2u:0u)|(wheels && yaw_ok?4u:0u);
    /* An unpaired but fresh physical return still bounds that bumper.
       Validity distinguishes actual zero clearance from a missing value. */
    if (!paired) {
        for (unsigned i=0;i<2;++i) {
            if (isfinite(gaps[i])) valid|=8u<<i;
            else gaps[i]=0.f;
        }
    }
    long front=lroundf(gaps[0]), rear=lroundf(gaps[1]);
    if (yaw_ok) training_peak_yaw=fmaxf(training_peak_yaw,fabsf(yaw));
    int yaw100=(int)lroundf(yaw*100.f), peak100=(int)lroundf(training_peak_yaw*100.f);
    long front_age=rays[0].stamp_ms?(long)(now-rays[0].stamp_ms):-1L;
    long rear_age=rays[1].stamp_ms?(long)(now-rays[1].stamp_ms):-1L;
    if (!trace_leg.stop_seen && state!=RUN) {
        trace_leg.stop_seen=true;
        trace_leg.stop_ms=now;
        trace_leg.stop_yaw100=yaw_ok?yaw100:32767;
        trace_leg.stop_peak100=peak100;
    }
    if (state==STOPPED || state==DONE) {
        snprintf(trace_leg.terminal,sizeof trace_leg.terminal,
                 " endmeta=%d/%d/%lu/%d/%d/%d/%d/%ld/%ld/%ld/%ld/%ld/%u/%d",
                 trace_leg.slip,trace_leg.trim100,(unsigned long)trace_leg.stop_ms,
                 trace_leg.stop_yaw100,trace_leg.stop_peak100,yaw100,peak100,
                 front,rear,front_age,rear_age,lroundf(along),valid,trace_leg.speed_mm_s);
        trace_leg.active=false;
    }
    int command=state==RUN?(int)lroundf(patrol.direction*row_left_command):0;
    char line[178];
    snprintf(line,sizeof line,"ROWTRACE run=%lu ms=%lu s=%d yaw100=%d peak100=%d gap=%d/%d age=%ld/%ld cmd=%d vel=%d valid=%u\r\n",
             (unsigned long)patrol.run_id,(unsigned long)now,(int)lroundf(patrol.s),
             yaw100,peak100,
             (int)front,(int)rear,
             front_age,rear_age,
             command,(int)lroundf(along),valid);
    platform_uart_log_optional(line);
    training_trace_ms=now;
}
static bool alignment_room(float yaw,float front,float rear) {
    return fabsf(yaw)<2.f && fabsf(front-rear-training.reference_diff)<=64.f &&
           front>=bus.nav.margin+15.f && rear>=bus.nav.margin+25.f;
}
static void report_jog_learning(void) {
    char msg[70];
    snprintf(msg,sizeof msg,"ROWLEARN left_milli=%d right_milli=%d\r\n",jog_slip_milli[1],jog_slip_milli[0]);
    platform_uart_write(msg);
}
static void jog_learning_save(uint32_t now) {
    if (training.active || !power_idle() || !row_wheels_still(now) || first_feedback_pending || key_raw || key_held ||
        manual.request || inspect_pending || upper_pick_busy() || pick_port.controller) {
        platform_uart_write("ROWLEARN REFUSED require idle and fresh zero wheel speeds\r\n"); return;
    }
    if (memcmp(jog_slip_milli,jog_saved_slip_milli,sizeof jog_slip_milli)) {
        uint32_t record=(0x17u<<27)|((uint32_t)(jog_slip_milli[1]+300)<<10)|(uint32_t)(jog_slip_milli[0]+300);
        if (!platform_progress_save(record)) {platform_uart_write("ROWLEARN REFUSED could not save\r\n"); return;}
        memcpy(jog_saved_slip_milli,jog_slip_milli,sizeof jog_slip_milli);
    }
    report_jog_learning();
}
static bool jog_learn_completed(void) {
    int distance=training.adaptive?ADAPTIVE_TRAIN_DISTANCE_MM:ROW_LENGTH_MM;
    if (state!=DONE || mission!=BASE_JOG || strcmp(reason,"END") || !patrol.have_line ||
        !patrol.direction || patrol.stop_mm!=distance || fabsf(patrol.s-distance)>6.f) return false;
    /* Independent, qualified two-face optical samples must cover most of
       this pass. A short segment, stalled run or interrupted leg is ineligible. */
    if (patrol.slip_sample_count<8u || patrol.slip_covered_mm<.65f*distance) return false;
    unsigned side=patrol.direction>0;
    float fit=clamp(1000.f*patrol.slip_displacement_mm/patrol.slip_covered_mm,-300.f,300.f);
    int prior=jog_slip_milli[side];
    jog_slip_milli[side]=prior+(int)lroundf(clamp(.65f*(fit-prior),-100.f,100.f));
    char msg[108];
    snprintf(msg,sizeof msg,"ROWFIT run=%lu dir=%s samples=%u coverage_mm=%d fit_milli=%d\r\n",
             (unsigned long)patrol.run_id,side?"LEFT":"RIGHT",patrol.slip_sample_count,
             (int)lroundf(patrol.slip_covered_mm),(int)lroundf(fit));
    platform_uart_write(msg); report_jog_learning();
    return true;
}
static bool jog_speed_value(const char *digits,int maximum,int *limit) {
    char *end;
    long value=strtol(digits,&end,10);
    if (*digits<'0' || *digits>'9' || *end ||
        value<JOG_SPEED_MIN_MM_S || value>maximum) return false;
    *limit=(int)value;
    return true;
}
static void start_jog(uint32_t now,const char *args,bool train_leg,int jog_speed) {
    if (training.active!=train_leg) { platform_uart_write("ROWTRAIN REFUSED session owns chassis\r\n"); return; }
    bool auto_pick=!train_leg && !strncmp(args,"pick ",5);
    if (auto_pick) args+=5;
    bool require_ridge=!strncmp(args,"ridge ",6);
    if (require_ridge) args+=6;
    int direction;
    if (!strncmp(args,"left",4)) {direction=1; args+=4;}
    else if (!strncmp(args,"right",5)) {direction=-1; args+=5;}
    else if (!auto_pick && !require_ridge && !strncmp(args,"forward",7)) {direction=0; args+=7;}
    else {platform_uart_write("ROWJOG REFUSED direction\r\n");return;}
    long distance=JOG_DEFAULT_MM;
    const char *tail="";
    if (*args) {
        char *end;
        if (*args++!=' ' || *args<'0' || *args>'9') distance=0;
        else {
            errno=0;
            distance=strtol(args,&end,10);
            if (errno==ERANGE) distance=0;
            tail=end;
        }
    }
    bool extended=direction && distance>JOG_SHORT_MM;
    if (distance<JOG_MIN_MM || distance>INT32_MAX || (!direction && distance>JOG_SHORT_MM)) {
        platform_uart_write("ROWJOG REFUSED invalid distance in mm\r\n"); return;
    }
    bool supplied=!strncmp(tail," rearover ",10);
    int overhang=jog_rear_overhang_mm;
    if (supplied) {
        const char *digits=tail+10;
        char *end;
        long value=strtol(digits,&end,10);
        if (*digits<'0' || *digits>'9' || value>200) {
            platform_uart_write("ROWJOG REFUSED rearover 0..200 mm\r\n"); return;
        }
        overhang=(int)value;
        tail=end;
    }
    if (!strncmp(tail," speed ",7)) {
        if (!direction || train_leg || !jog_speed_value(tail+7,JOG_SPEED_MAX_MM_S,&jog_speed)) {
            platform_uart_write("ROWJOG REFUSED speed 80..650 mm/s for manual lateral jog\r\n"); return;
        }
        tail="";
    }
    if (*tail) { platform_uart_write("ROWJOG REFUSED unexpected jog argument\r\n"); return; }
    bool fast_manual=jog_speed>ROW_SCOUT_MM_S;
    if (supplied && !(require_ridge || extended || fast_manual)) {
        platform_uart_write("ROWJOG REFUSED rearover 0..200 mm\r\n"); return;
    }
    if (!fw_sync_ready()) { platform_uart_write("ROWJOG REFUSED firmware sync\r\n"); return; }
    if (state==RUN || state==STOPPING || first_feedback_pending || key_raw || key_held ||
        manual.request || inspect_pending || upper_pick_busy() || (upper_ready && upper_pick_fault()) ||
        x5.current.job || x5_bench_locked(&x5) || pick_port.controller || bus.monitor_stopped ||
        !row_wheels_still(now) || !wit_imu_yaw_fresh(&imu,now,200u)) {
        platform_uart_write("ROWJOG REFUSED busy or feedback unavailable\r\n"); return;
    }
    RowPatrol jog;
    row_patrol_init(&jog,direction,now);
    jog.jog_recenter=direction && !train_leg && !auto_pick;
    jog.jog_manual_launch=jog.jog_recenter && distance>=120;
    jog.jog_speed_limit_mm_s=(float)jog_speed;
    bool long_lateral=direction && (train_leg || require_ridge);
    if (long_lateral || extended || fast_manual) {
        jog.slip_ratio=.001f*jog_slip_milli[direction>0];
        jog.rear_extension_mm=fmaxf(0.f,bus.nav.sensor_offset[NAV_REAR]+overhang-.5f*bus.nav.body_length);
        jog.rear_reserve_mm=10.f;
    }
    if (direction && (require_ridge || !row_open_selected)) {
        NavRange ranges[4]; rows_laser_snapshot(ranges);
        float start_yaw=train_leg ? wit_imu_wrap_deg(imu.sample.yaw_deg-training.yaw_deg) : 0.f;
        row_patrol_track_ridges(&jog,&bus.nav,ranges,now,cosf(start_yaw*.01745329252f),0.f);
        bool recenter=!train_leg;
        if ((long_lateral || extended || fast_manual) && !(recenter ?
            row_ridge_recenter(&jog,&bus.nav,ranges,now,start_yaw,0.f,0.f) :
            row_ridge_body_clear(&jog,&bus.nav,ranges,now,start_yaw))) {
            platform_uart_write("ROWJOG REFUSED ridge clearance\r\n"); return;
        }
        if (require_ridge && !jog.have_line) {
            rows_laser_set_mask(ALL_LASERS);
            platform_uart_write("ROWJOG REFUSED no fresh paired ridge ranges\r\n"); return;
        }
    }
    if (jog.have_line && long_lateral && !jog_heading_fresh(now)) {
        platform_uart_write("ROWJOG REFUSED no fresh heading and angular rate\r\n"); return;
    }
    if (jog.have_line && (extended || fast_manual) && !supplied && !jog_rear_overhang_set) {
        platform_uart_write("ROWJOG REFUSED measured rearover required\r\n"); return;
    }
    jog.stop_mm=(int)distance;
    if (auto_pick) {
        start_row220_route(now,direction,true,!require_ridge && row_open_selected,&jog);
        if (state==RUN && supplied) { jog_rear_overhang_mm=overhang; jog_rear_overhang_set=true; }
        return;
    }
    if (bus.fault) {
        if (!base_fault_ready(&bus,now)) {
            platform_uart_write("ROWJOG REFUSED wheel drive protection or no fresh stationary feedback\r\n"); return;
        }
        BaseConfig config=bus.c; NavConfig nav=bus.nav;
        base_init(&bus,&config,&nav);
    }
    if (!base_start(&bus,0.f)) { platform_uart_write("ROWJOG REFUSED base unavailable\r\n"); return; }
    if (supplied) { jog_rear_overhang_mm=overhang; jog_rear_overhang_set=true; }
    /* Reuse the finite lateral speed controller. The jog never opens a vision
       run, emits a route handshake or accepts a pick. */
    patrol=jog;
    patrol.jog_cold_start=(long_lateral && jog.have_line) || jog.jog_manual_launch;
    patrol.jog_rolling_profile=long_lateral;
    patrol.jog_adaptive=train_leg && training.adaptive;
    if (jog.have_line && direction && !train_leg)
        patrol.drift_slip=jog_learned_drift[direction>0 ? 1 : 0];
    bus.track_start_orders=patrol.jog_cold_start;
    patrol.run_id=platform_row_nonce();
    if (!patrol.run_id) patrol.run_id=now?now:1u;
    mission=BASE_JOG; state=RUN; reason="START"; control_ms=now;
    jog_drive_report_ms=now;
    jog_end_ms=0;
    jog_end_coast=false;
    jog_zero_since=0;
    memset(&jog_load,0,sizeof jog_load);
    memset(&jog_tracking,0,sizeof jog_tracking);
    memset(&jog_recovery,0,sizeof jog_recovery);
    jog_traction_log.count=0;
    jog_traction_log.run=patrol.run_id;jog_traction_log.start_ms=now;
    memset(&jog_faces,0,sizeof jog_faces);
    row_forward_command=row_left_command=row_forward_feedback=0.f;
    yaw0=train_leg ? training.yaw_deg : imu.sample.yaw_deg;
    have_yaw=true; yaw_error=row_turn=speed=0.f;
    trim=train_leg ? training.bias[direction>0] :
         (jog.have_line && long_lateral ? selected_yaw_bias[direction>0] : 0.f);
    memset(&trace_leg,0,sizeof trace_leg);
    if (train_leg) {
        training.leg=true;
        training.steady_s=training.sample_s=training.trim_sum=0.f;
        training_peak_yaw=fabsf(wit_imu_wrap_deg(imu.sample.yaw_deg-training.yaw_deg));
        trace_leg.active=true; trace_leg.run=patrol.run_id; trace_leg.reference=training.yaw_deg;
        trace_leg.slip=jog_slip_milli[direction>0]; trace_leg.trim100=(int)lroundf(trim*100.f);
        trace_leg.speed_mm_s=jog_speed?jog_speed:JOG_SPEED_MAX_MM_S;
        char candidate[112];
        snprintf(candidate,sizeof candidate,"ROWCAND run=%lu dir=%s slip_milli=%d trim100=%ld speed_mm_s=%d\r\n",
                 (unsigned long)patrol.run_id,direction>0?"LEFT":"RIGHT",
                 jog_slip_milli[direction>0],lroundf(trim*100.f),trace_leg.speed_mm_s);
        platform_uart_write(candidate);
        report_training_trace(now);
    }
    memset(&heading,0,sizeof heading);
    reset_wheel_smoother();
    bus.od.x_mm=bus.od.y_mm=0.f; zero_started=false;
    bus.lateral_scale=selected_scale(direction);
    recording_row=false; row_right_trigger=false;
    report(now);
}
static void training_profile(uint32_t now,const char *args) {
    if (*args) {
        long v[4];
        for (unsigned i=0;i<4;++i) {
            char *end;
            if (*args++!=' ' || (*args!='-' && (*args<'0' || *args>'9'))) goto invalid;
            v[i]=strtol(args,&end,10);
            if (end==args || v[i]<-300 || v[i]>300) goto invalid;
            args=end;
        }
        if (*args) goto invalid;
        if (training.leg || !power_idle() || !row_wheels_still(now) || first_feedback_pending ||
            key_raw || key_held || manual.request || inspect_pending || upper_pick_busy() || pick_port.controller) {
            platform_uart_write("ROWTRAIN REFUSED profile busy\r\n"); return;
        }
        for (unsigned i=0;i<2;++i) {
            jog_slip_milli[i]=(int)v[2*i];
            selected_yaw_bias[i]=training.bias[i]=(float)v[2*i+1]*.01f;
        }
    }
    char reply[100];
    snprintf(reply,sizeof reply,"ROWPROFILE right=%d/%ld left=%d/%ld\r\n",jog_slip_milli[0],
             lroundf(training.bias[0]*100.f),jog_slip_milli[1],lroundf(training.bias[1]*100.f));
    platform_uart_write(reply);
    return;
invalid:
    platform_uart_write("ROWTRAIN REFUSED profile expects four integers in -300..300\r\n");
}
static void training_command(uint32_t now,const char *args) {
    if (!strcmp(args,"profile") || !strncmp(args,"profile ",8)) {training_profile(now,args+7); return;}
    if (!strcmp(args,"pose")) {
        float yaw=wit_imu_wrap_deg(imu.sample.yaw_deg-training.yaw_deg),f=0.f,b=0.f;
        bool valid=training.active && jog_heading_fresh(now) && training_gaps(now,yaw,jog_rear_overhang_mm,&f,&b);
        char msg[100];
        snprintf(msg,sizeof msg,"ROWPOSE valid=%u ready=%u yaw_cdeg=%ld gapdiff_mm=%ld ref_mm=%ld\r\n",
                 (unsigned)valid,(unsigned)(valid && departure_window(yaw,f-b)),lroundf(yaw*100.f),
                 lroundf(f-b),lroundf(training.reference_diff));
        platform_uart_write(msg);
        return;
    }
    if (!strcmp(args,"status")) {
        char reply[120];
        snprintf(reply,sizeof reply,"ROWTRAIN active=%u next=%s yaw0_cdeg=%ld trim10=%ld/%ld\r\n",
                 (unsigned)training.active,training.next>0?"LEFT":"RIGHT",lroundf(training.yaw_deg*100.f),
                 lroundf(training.bias[0]*10.f),lroundf(training.bias[1]*10.f));
        platform_uart_write(reply);
        return;
    }
    if (!strcmp(args,"end")) {
        bool running=training.leg;
        training_stop("TRAIN END");
        if (running) finish("TRAIN END",false);
        platform_uart_write("ROWTRAIN END\r\n");
        return;
    }
    if (!strcmp(args,"begin") || !strncmp(args,"begin ",6)) {
        int overhang=jog_rear_overhang_mm;
        float reference=imu.sample.yaw_deg;
        bool supplied=args[5]==' ';
        const char *option="";
        if (supplied) {
            const char *value=args+6;
            char *tail;
            long mm=strtol(value,&tail,10);
            if (*value<'0' || *value>'9' || mm>200) {
                platform_uart_write("ROWTRAIN REFUSED rearover 0..200 mm\r\n"); return;
            }
            overhang=(int)mm;
            if (!strncmp(tail," yaw ",5)) {
                const char *num=tail+5;
                long cdeg=strtol(num,&tail,10);
                if ((*num!='-' && (*num<'0' || *num>'9')) || num==tail || cdeg< -18000 || cdeg>18000) {
                    platform_uart_write("ROWTRAIN REFUSED reference yaw\r\n");return;
                }
                reference=cdeg*.01f;
            }
            option=tail;
        } else if (!jog_rear_overhang_set) {
            platform_uart_write("ROWTRAIN REFUSED measured rearover required\r\n"); return;
        }
        bool adaptive=!strcmp(option," adaptive");
        if (*option && !adaptive) {
            platform_uart_write("ROWTRAIN REFUSED unexpected begin argument\r\n"); return;
        }
        if (training.active || !power_idle() || key_raw || key_held || inspect_pending || manual.request ||
            bus.monitor_stopped || bus.fault || pick_port.controller || upper_pick_busy() ||
            (upper_ready && upper_pick_fault()) || power_read.id || !row_wheels_still(now) || !jog_heading_fresh(now)) {
            platform_uart_write("ROWTRAIN REFUSED require idle, stationary wheels and fresh IMU\r\n"); return;
        }
        RowPatrol test;
        NavRange ranges[4];
        row_patrol_init(&test,-1,now);
        test.rear_extension_mm=fmaxf(0.f,bus.nav.sensor_offset[NAV_REAR]+overhang-.5f*bus.nav.body_length);
        test.rear_reserve_mm=10.f;
        rows_laser_snapshot(ranges);
        float f,b;
        float yaw=wit_imu_wrap_deg(imu.sample.yaw_deg-reference);
        if (fabsf(yaw)>=2.f) {platform_uart_write("ROWTRAIN REFUSED departure heading\r\n");return;}
        if (!training_gaps(now,yaw,overhang,&f,&b) ||
            !row_patrol_track_ridges(&test,&bus.nav,ranges,now,cosf(yaw*.01745329252f),0.f) ||
            !row_ridge_body_clear(&test,&bus.nav,ranges,now,yaw) ||
            (fabsf(yaw)>.8f && (f<bus.nav.margin+15.f || b<bus.nav.margin+25.f))) {
            platform_uart_write("ROWTRAIN REFUSED paired ridge clearance\r\n"); return;
        }
        training_cancel();
        training.active=true;
        training.adaptive=adaptive;
        if (adaptive) {
            memcpy(training.previous_slip,jog_slip_milli,sizeof jog_slip_milli);
            memcpy(training.previous_yaw_bias,selected_yaw_bias,sizeof selected_yaw_bias);
        }
        training.yaw_deg=reference;
        training.reference_diff=clamp(f-b,-6.f,6.f);
        jog_rear_overhang_mm=overhang;
        jog_rear_overhang_set=true;
        platform_uart_write("ROWTRAIN READY\r\n");
        return;
    }
    int dir;
    if (!strncmp(args,"right ",6)) { dir=-1; args+=6; }
    else if (!strncmp(args,"left ",5)) { dir=1; args+=5; }
    else {platform_uart_write("ROWTRAIN REFUSED unknown command\r\n"); return;}
    char *tail;
    long distance=strtol(args,&tail,10);
    if (*args<'0' || *args>'9' || distance!=(training.adaptive?ADAPTIVE_TRAIN_DISTANCE_MM:ROW_LENGTH_MM)) {
        platform_uart_write("ROWTRAIN REFUSED leg distance\r\n"); return;
    }
    int jog_speed=0;
    int speed_max=training.adaptive?ADAPTIVE_TRAIN_SPEED_MAX_MM_S:JOG_SPEED_MAX_MM_S;
    if (*tail && (strncmp(tail," speed ",7) || !jog_speed_value(tail+7,speed_max,&jog_speed))) {
        platform_uart_write("ROWTRAIN REFUSED speed\r\n"); return;
    }
    if (!training.active || training.leg || dir!=training.next || !jog_rear_overhang_set) {
        platform_uart_write("ROWTRAIN REFUSED inactive, busy or unexpected direction\r\n"); return;
    }
    float yaw=wit_imu_wrap_deg(imu.sample.yaw_deg-training.yaw_deg),front,rear;
    if (!jog_heading_fresh(now) || fabsf(yaw)>=2.f) {
        training_cancel();
        platform_uart_write("ROWTRAIN REFUSED departure heading\r\n"); return;
    }
    if (!training_gaps(now,yaw,jog_rear_overhang_mm,&front,&rear) ||
        (!departure_window(yaw,front-rear) && !alignment_room(yaw,front,rear))) {
        if (training.adaptive) training_cancel();
        platform_uart_write("ROWTRAIN REFUSED start alignment clearance\r\n"); return;
    }
    training.align=departure_window(yaw,front-rear) ? ALIGN_NONE : ALIGN_START;
    training.align_ms=now; training.align_x=training.align_s=0.f;
    training.settle_forward=training.settle_turn=0.f;
    char leg[24];
    snprintf(leg,sizeof leg,"ridge %s %ld",dir<0?"right":"left",distance);
    start_jog(now,leg,true,jog_speed);
    if (!training.leg) {
        if (training.adaptive) training_cancel();
        platform_uart_write("ROWTRAIN REFUSED leg unavailable\r\n");
    }
}
static void tick_first_feedback(uint32_t now) {
    if (!first_feedback_pending) return;
    if (!cold_key_idle(now)) {
        first_feedback_pending=false;
        if (state==READY) reason="KEY FIRST FEEDBACK CANCELLED";
        report_first_feedback("FIRST FEEDBACK CANCELLED");
    } else if (now-first_feedback_at>=1500u) {
        first_feedback_pending=false;
        reason="KEY FIRST FEEDBACK TIMEOUT";
        report_first_feedback("FIRST FEEDBACK TIMEOUT");
    } else if (bus.speed_mask==15u && imu.sample.yaw_valid) {
        first_feedback_pending=false;
        start_row220(now,-1,true,row_open_selected);
    }
}
static void keys(uint32_t now,uint8_t mask) {
    /* Debounce pressed/released as a group. Rolling to another direction
       without a stable release stays within the same physical press. */
    if ((mask!=0)!=(key_raw!=0) || key_raw==0xff) key_ms=now;
    key_raw=mask;
    if (now-key_ms<25u) return;
    key_held=mask;
    if (!mask) { key_armed=true; return; }
    if (!key_armed) return;
    key_armed=false;
    if (wheel_cfg.id) return;
    if (training.active) {
        training_stop("KEY STOP");
        finish("KEY STOP",false);
        return;
    }
    char msg[72];
    snprintf(msg,sizeof msg,"ROW220 KEY mask=0x%X state=%s\r\n",mask,states[state]);
    platform_uart_write(msg);
    if (first_feedback_pending) {
        first_feedback_pending=false;
        if (state==READY && !x5.current.job && !x5_bench_locked(&x5) && !pick_port.controller) {
            reason="KEY CANCEL FIRST FEEDBACK";
            report_first_feedback("CANCEL FIRST FEEDBACK");
            return;
        }
    }
    /* WAIT precedes the first base_start. Cancel the pending departure without
       sending FE to idle drives, provided all four speeds are freshly zero. */
    if (state==RUN && mission==ROW220 && patrol.phase==RW_WAIT && bus.mode==BASE_OFF &&
        !bus.fault && !bus.monitor_stopped && !upper_pick_busy() && !upper_pick_fault() &&
        !x5.current.job && !x5_bench_locked(&x5) && !pick_port.controller && row_wheels_still(now)) {
        finish_run("KEY CANCEL WAIT",false,false);
        report(now);
        return;
    }
    if (state==RUN || state==STOPPING || x5.current.job || x5_bench_locked(&x5) || pick_port.controller) {
        stop_pc_pick(now);
        finish("KEY STOP",false);
        return;
    }
    if ((bus.speed_mask!=15u || !imu.sample.yaw_valid) && cold_key_idle(now)) {
        first_feedback_pending=true; first_feedback_at=now;
        reason="KEY WAIT FIRST FEEDBACK";
        report_first_feedback("WAIT FIRST FEEDBACK");
    } else start_row220(now,-1,true,row_open_selected);
}

/* Sample positions refer to the midpoint of the laser exposure, not the
   later instant that its IRQ result reached the controller. */
static float at_ray(const NavInput *in,const NavRange *r,float along) {
    float delta=(float)in->odom_age_ms-(float)(in->now_ms-r->stamp_ms)-50.f;
    return progress+along*delta*.001f;
}

/* Wall range is used as a state event. A usable end wall must get closer
   with wheel travel, be near the mapped end and occupy two distinct frames. */
static bool observe_wall(const NavInput *in,const NavRange *r,float along) {
    uint32_t now=in->now_ms;
    uint32_t prev=wall.stamp;
    if (!new_sample(r,&wall.stamp)) return false;
    if (!hit(r,now) || wall.stamp-prev>FRESH_MS) wall.near_hits=wall.hazard_hits=wall.clear_hits=0;
    if (!hit(r,now)) return false;
    if (wall.stamp-wall.good_ms>650u) wall.ref=wall.closing=false;
    wall.good_ms=wall.stamp;
    float p=at_ray(in,r,along);
    float travel=p-wall.ref_p, drop=wall.ref_ray-r->mm;
    if (!wall.ref || travel>=32.f || fabsf(drop)>travel+100.f) {
        if (wall.ref && travel>=32.f && drop>.35f*travel && drop<1.8f*travel+12.f) {
            wall.closing=true;
            wall.closing_p=p;
            wall.intercept=p+r->mm;
        }
        wall.ref=true;
        wall.ref_p=p; wall.ref_ray=r->mm;
    }
    bool tracked=wall.closing && p-wall.closing_p<120.f &&
                 fabsf(p+r->mm-wall.intercept)<65.f;
    float gap=200.f-bus.nav.sensor_offset[face];
    float intercept_error=fabsf(p+r->mm-gap-length);
    float window=length*.14f;
    bool on_map=intercept_error<=window;
    if (wall.hold) {
        if (r->mm>500.f || (on_map && r->mm>gap+25.f)) ++wall.clear_hits;
        else wall.clear_hits=0;
        if (wall.clear_hits<2) return false;
        wall.hold=false;
        wall.hazard_hits=wall.near_hits=0;
    }
    if (tracked && on_map && r->mm<400.f) wall.slow=true;
    bool near=tracked && on_map && r->mm<=gap+12.f;
    wall.near_hits=near ? wall.near_hits+1 : 0;
    if (r->mm<48.f || (!on_map && tracked && r->mm<450.f) ||
        (!on_map && p>45.f && r->mm<240.f && !tracked)) {
        if (++wall.hazard_hits>=2) {
            wall.hold=true; wall.clear_hits=0;
            return false;
        }
    } else wall.hazard_hits=0;
    return wall.near_hits>=2;
}

/* Moving backwards by one pitch: pass the end of a ridge, find its trailing
   edge, then advance half a furrow on encoders. A missing sample is not an edge. */
static void observe_opening(const NavInput *in,const NavRange r[4],float along) {
    const NavRange *s=&r[inner];
    uint32_t prev=opening.stamp;
    if (opening.found_edge || !new_sample(s,&opening.stamp)) return;
    if (s->stamp_ms-prev>FRESH_MS) opening.near_hits=opening.far_hits=0;
    float p=at_ray(in,s,along);
    if (p<110.f || p>620.f) return;
    bool live=hit(s,in->now_ms);
    if (live && s->mm<165.f) {
        opening.far_hits=0;
        if (!opening.near_hits) opening.first_near=p;
        if (++opening.near_hits>=2 && p-opening.first_near>=65.f) opening.saw_ridge=true;
        opening.last_near=p;
        return;
    }
    opening.near_hits=0;
    unsigned outer=opposite(inner);
    bool outer_wall=hit(&r[outer],in->now_ms) && fabsf(r[outer].mm-(200.f-bus.nav.sensor_offset[outer]))<40.f;
    bool weak_open=s->kind==NAV_UNKNOWN && in->now_ms-s->stamp_ms<=FRESH_MS &&
                   (rows_laser_weak_mask()&(1u<<inner)) && outer_wall;
    if (!opening.saw_ridge || p<390.f || (!(live && s->mm>350.f) && !weak_open)) {
        opening.far_hits=0;
        return;
    }
    if (!opening.far_hits) opening.first_open=p;
    if (opening.first_open-opening.last_near>90.f) return;
    if (++opening.far_hits>=2) {
        float edge=.5f*(opening.first_open+opening.last_near);
        target=edge+200.f;
        opening.found_edge=true;
    }
}
static float braking_speed(float remaining,float cruise,float decel,float delay) {
    if (remaining<=0) return 0;
    /* Invert remaining = v*delay + v^2/(2*a). */
    float av=decel*delay;
    return fminf(cruise,sqrtf(av*av+2.f*decel*remaining)-av);
}
static float brake_limit(float remaining,float cruise) {
    return braking_speed(remaining,cruise,700.f,.28f);
}
/* Infer the stopping coordinate from CH0 at the time of each exposure.
   Keep the last confirmed endpoint through a missed frame. The nominal
   distance alone never authorises the first rightward traverse. */
static float entry_speed(const NavInput *in,const NavRange *front,float along,float current,float ca) {
    const NavConfig *c=&bus.nav;
    /* Nominal optical range 105 mm, corresponding to ~95 mm bumper clearance. */
    float centre=105.f+c->sensor_offset[NAV_FRONT];
    float gap=centre-c->sensor_offset[NAV_FRONT];
    float nominal=length+.5f*c->lane_width-centre;
    bool aligned=fabsf(yaw_error)<10.f;
    uint32_t previous_stamp=entry.stamp;
    if (new_sample(front,&entry.stamp)) {
        bool valid=aligned && hit(front,in->now_ms);
        if (valid) {
            float end=at_ray(in,front,along)+(front->mm+c->sensor_offset[NAV_FRONT])*ca-centre;
            if (entry.previous_valid && entry.stamp-previous_stamp<=FRESH_MS &&
                fabsf(end-entry.previous_end)<=55.f) {
                entry.end=.5f*(end+entry.previous_end);
                entry.confirmed=true;
                entry.fix_ms=entry.stamp;
                entry.braking_range=front->mm-gap<500.f;
                if (fabsf(entry.end-nominal)<=ENTRY_MAP_TOL_MM &&
                    front->mm<=gap+105.f && entry.previous_range<=gap+150.f)
                    entry.docking=true;
            }
            entry.previous_end=end;
            entry.previous_range=front->mm;
        }
        entry.previous_valid=valid;
    }
    /* A good, distant return permits travel beyond nominal. Without any
       fix, brake at nominal and await CH0. Never silently pass a known wall. */
    float end=nominal;
    bool fresh_fix=entry.confirmed && in->now_ms-entry.fix_ms<=FRESH_MS;
    if (fresh_fix)
        end=fminf(entry.end,nominal+ENTRY_MAP_TOL_MM);
    else if (entry.braking_range)
        end=fminf(entry.end,nominal);
    /* The real vehicle coasted ~131 mm at 277 mm/s during the v3 handoff.
       Prepare for the earliest plausible wall, keeping a search speed until
       CH0 locates it. Only confirmed range can start final docking. */
    float early=braking_speed(nominal-ENTRY_MAP_TOL_MM-current,ENTRY_CRUISE_MM_S,700.f,.48f);
    float v=fminf(fmaxf(early,115.f),braking_speed(end-current,ENTRY_CRUISE_MM_S,700.f,.48f));
    v=fmaxf(0.f,v-.65f*fmaxf(0.f,along-v));
    if (v<1.f) reason="WAIT FRONT WALL";
    else if (v<ENTRY_CRUISE_MM_S) reason="ENTRY BRAKE";
    return v;
}
static void drive_field(float along,float transverse,float turn,float ca,float sa,uint32_t now) {
    float f=front_dir*along-left_dir*transverse, l=left_dir*along+front_dir*transverse;
    float rpm[4];
    nav_mix(&bus.nav,ca*f+sa*l,ca*l-sa*f,turn,rpm);
    base_command_raw(&bus,rpm,now);
}
/* Confirm fresh zero-speed reports after issuing zero; motion feedback from
   before the stop command cannot release the car into the next furrow. */
static bool stationary(const NavInput *in,float rate) {
    if (in->peak_wheel_mm_s>5.f || fabsf(rate)>2.f) { zero_started=false; return false; }
    if (!zero_started) { zero_started=true; zero_ms=in->now_ms; return false; }
    if (in->now_ms-zero_ms<100u) return false;
    for (unsigned w=0;w<NAV_WHEEL_COUNT;++w)
        if ((int32_t)(bus.speed_ms[w]-zero_ms)<=0) return false;
    return true;
}
static bool stopped_on_encoders(const NavInput *in,float rate) {
    if (bus.sync_zero || !bus.batch_submitted) { zero_started=false; return false; }
    return stationary(in,rate) && (int32_t)(bus.od_ms-zero_ms)>0;
}
/* In the cleared entry lane CH0 repeatedly reports 0.48--0.65 m
   while the wheels cover metres. A fixed wall loses approximately one mm
   of range per mm travelled. Classify only distinct, fresh measurements. */
static void classify_entry_echo(bool valid,float position,float range,bool consecutive) {
    if (!valid || !consecutive || range<450.f || range>750.f) {
        straight.have_reference=false;
        straight.travelling_echo=false;
    }
    if (!valid || range<450.f || range>750.f) return;
    if (!straight.have_reference) {
        straight.reference_position=position;
        straight.reference_range=range;
        straight.have_reference=true;
    } else {
        float travel=position-straight.reference_position;
        float drop=straight.reference_range-range;
        float short_travel=fmaxf(0,position-straight.last_position);
        if (drop>18.f+.45f*fmaxf(0,travel) ||
            straight.last_range-range>12.f+.42f*short_travel)
            straight.travelling_echo=false;
        if (travel>=170.f) {
            straight.travelling_echo=drop<=.25f*travel &&
                straight.last_range-range<=12.f+.42f*short_travel;
            straight.reference_position=position;
            straight.reference_range=range;
        }
    }
    straight.last_position=position;
    straight.last_range=range;
}
/* Shared by forward entry and reverse. Speed is signed along the leg. */
static void update_straight_speed(float goal,float dt) {
    const float jerk=8000.f;
    float delta=goal-speed;
    float desired_accel=copysignf(sqrtf(2.f*jerk*fabsf(delta)),delta);
    float accel=reverse_leg.active ? 900.f : mission==ARC_FIRST ? 850.f : STRAIGHT_ACCEL;
    float decel=reverse_leg.active ? 950.f : mission==ARC_FIRST ? 900.f : STRAIGHT_DECEL;
    desired_accel=clamp(desired_accel,-decel,accel);
    straight.accel+=clamp(desired_accel-straight.accel,-jerk*dt,jerk*dt);
    float change=straight.accel*dt;
    if ((delta>=0 && change>=delta) || (delta<=0 && change<=delta)) {
        speed=goal; straight.accel=0;
    } else speed+=change;
}
/* A side-facing CH7 crosses the upper edge of the fifth ridge before the
   chassis does. Bracket that edge with actual near and far measurements.
   A missing or weak return cannot serve as the far side of the bracket. */
static void observe_entry_edge(const NavInput *in,const NavRange *side,float along,float sa) {
    if (straight.edge.found || !hit(side,in->now_ms) || straight.edge.stamp==side->stamp_ms ||
        fabsf(yaw_error)>6.f) return;
    uint32_t interval=side->stamp_ms-straight.edge.stamp;
    straight.edge.stamp=side->stamp_ms;
    float pos=at_ray(in,side,along)+bus.nav.sensor_offset[NAV_RIGHT]*sa;
    float expected=length+FRONT_STOP+bus.nav.sensor_offset[NAV_FRONT]-bus.nav.headland;
    if (pos<expected-465.f || pos>expected+225.f) return;
    if (side->mm<=220.f) {
        if (!straight.edge.near || interval>500u || straight.edge.opens) {
            straight.edge.first_near=pos;
            straight.edge.ridge=false;
        }
        straight.edge.opens=0;
        straight.edge.near=true;
        straight.edge.last_near=pos;
        straight.edge.beam_pad=8.f+.2f*side->mm;
        if (pos-straight.edge.first_near>=50.f) straight.edge.ridge=true;
        return;
    }
    if (!straight.edge.ridge || side->mm<380.f || pos<expected-225.f ||
        straight.edge.last_near<expected-290.f) return;
    if (!straight.edge.opens || interval>350u) {
        straight.edge.first_open=pos;
        straight.edge.opens=1u;
        return;
    }
    float width=straight.edge.first_open-straight.edge.last_near;
    /* Both the trailing corner and the front bumper must fit even if the
       physical edge is at either extreme of the optical bracket. */
    float low=straight.edge.last_near-straight.edge.beam_pad;
    float high=straight.edge.first_open+straight.edge.beam_pad;
    float room=bus.nav.headland-bus.nav.sensor_offset[NAV_FRONT]-52.f
               -.5f*(bus.nav.body_length+bus.nav.body_width*fabsf(sa))-bus.nav.margin;
    if (width>=0.f && high-low+6.f<=room) {
        straight.edge.low=low;
        straight.edge.high=high;
        straight.edge.found=true;
    }
}
/* Fit the same local wall on successive exposures before moving towards it.
   At a passage opening, distant and missing returns cannot draw the car in. */
static float follow_side(WallFollower *w,const NavRange *ray,uint32_t now,
                         float normal_now,float v_away,bool allow_inward) {
    bool local=hit(ray,now) && ray->mm<=170.f;
    if (local && ray->stamp_ms!=w->stamp) {
        uint32_t elapsed=ray->stamp_ms-w->stamp;
        float captured=normal_now-v_away*((now-ray->stamp_ms+50u)*.001f);
        float delta=captured-w->normal_at_capture;
        bool pair=w->frames && elapsed>=12u && elapsed<=240u &&
                  fabsf(ray->mm-w->raw_mm-delta)<20.f;
        if (pair) {
            if (w->pairs<2u) ++w->pairs;
            float k=elapsed/(80.f+elapsed);
            w->filtered_mm+=delta+k*(ray->mm-w->filtered_mm-delta);
            float optical=1000.f*(w->raw_mm-ray->mm)/(float)elapsed;
            float kr=elapsed/(150.f+elapsed);
            w->closing+=kr*(clamp(optical,-240.f,240.f)-w->closing);
        } else {
            w->pairs=0;
            w->filtered_mm=ray->mm;
            w->closing=-v_away;
        }
        unsigned mm=(unsigned)ray->mm;
        if (!w->frames || mm<w->min_mm) w->min_mm=mm;
        if (mm>w->max_mm) w->max_mm=mm;
        ++w->frames;
        if (mm>=71u && mm<=79u) ++w->in_band;
        w->stamp=ray->stamp_ms;
        w->raw_mm=ray->mm;
        w->normal_at_capture=captured;
    }
    if (!w->frames || now-w->stamp>450u) { w->gap_now=4000.f; return 0.f; }
    float moved=clamp(normal_now-w->normal_at_capture,-45.f,45.f);
    w->gap_now=w->filtered_mm+moved;
    if (local) w->gap_now=fminf(w->gap_now,ray->mm);
    float rate=.70f*w->closing-.30f*v_away;
    float err=75.f-w->gap_now+clamp(.16f*rate,-8.f,12.f);
    float goal=err>4.f ? 2.2f*(err-4.f) : err< -4.f ? 1.2f*(err+4.f) : 0.f;
    /* Reserve lateral braking space before the 65 mm floor. At entry and
       at the right-to-back turn the tyres can still carry sideways speed. */
    float closing=fmaxf(0.f,fmaxf(rate,-v_away));
    float coast=clamp(.28f*closing+closing*closing/1000.f,0.f,48.f);
    float shortfall=65.f-(w->gap_now-coast);
    if (shortfall>0.f) goal=fmaxf(goal,3.f*shortfall);
    if (!allow_inward || !local || !w->pairs || now-w->stamp>FRESH_MS)
        goal=fmaxf(0.f,goal);
    return clamp(goal,-30.f,95.f);
}
static void straight_run(const NavInput *in,const NavRange r[4],float along,float current,
                         float rate,float turn,float ca,float sa,float dt) {
    uint32_t now=in->now_ms;
    const NavRange *front=&r[NAV_FRONT], *left=&r[NAV_LEFT];
    uint32_t prev_stamp=straight.stamp;
    if (new_sample(front,&straight.stamp)) {
        bool valid=hit(front,now);
        classify_entry_echo(valid,at_ray(in,front,along),front->mm,
                            straight.stamp-prev_stamp<=FRESH_MS);
        if (valid) {
            float wall_pos=at_ray(in,front,along)+front->mm;
            if (straight.previous_valid && straight.stamp-prev_stamp<=FRESH_MS &&
                fabsf(wall_pos-straight.previous_wall)<=65.f) {
                straight.wall=.5f*(wall_pos+straight.previous_wall);
                straight.fix_ms=straight.stamp; straight.confirmed=true;
            }
            straight.previous_wall=wall_pos;
        }
        straight.previous_valid=valid;
    }
    straight.wheel_speed=along;
    straight.peak=fmaxf(straight.peak,along);
    bool fresh=straight.confirmed && now-straight.fix_ms<=FRESH_MS;
    float remaining=straight.wall-current-FRONT_STOP;
    /* Use speed at this tick for brake onset. Once committed, ramp at a
       constant 800 mm/s^2; do not reaccelerate as the wheels slow down. */
    float moving=fmaxf(0.f,fmaxf(speed,along));
    float braking_distance=moving*.48f+moving*moving/(2.f*STRAIGHT_DECEL)+10.f;
    bool paired=fresh && hit(front,now) && front->stamp_ms==straight.fix_ms;
    bool near_end=current>=length-800.f && fabsf(straight.wall-FRONT_STOP-length)<=ENTRY_MAP_TOL_MM;
    /* An occasional blank CH0 capture must not switch the braking reference
       back to the earliest possible map endpoint, often already behind us.
       Briefly propagate the confirmed end wall with encoder displacement. */
    bool mapped_hold=mission==ARC_FIRST && near_end && straight.confirmed &&
                     now-straight.fix_ms<=400u;
    if (mission==ARC_FIRST) observe_entry_edge(in,&r[NAV_RIGHT],along,sa);
    bool edge_fix=mission==ARC_FIRST && straight.edge.found && !mapped_hold;
    bool ridge_guide=mission==ARC_FIRST && straight.edge.ridge && !mapped_hold && !edge_fix;
    float gap_lower=straight.edge.low+bus.nav.headland-current-bus.nav.sensor_offset[NAV_FRONT];
    float rear_extent=.5f*(bus.nav.body_length*ca+bus.nav.body_width*fabsf(sa));
    float edge_target=fmaxf(straight.edge.low+bus.nav.headland-bus.nav.sensor_offset[NAV_FRONT]-FRONT_STOP,
                            straight.edge.high+rear_extent+bus.nav.margin+4.f);
    if (straight.braking && !near_end && paired && remaining>braking_distance+100.f &&
        straight.wall>straight.brake_wall+120.f) straight.braking=false;
    if (!straight.braking && paired && (near_end || front->mm<245.f) && remaining<=fmaxf(braking_distance,90.f)) {
        straight.braking=true; straight.brake_wall=straight.wall; ++straight.brakes;
    }
    bool transfer=mission==ARC_FIRST || mission==FULL_COURSE;
    float cruise=mission==ARC_FIRST ? THREE_LEG_CRUISE : transfer ? ENTRY_FORWARD_CRUISE : STRAIGHT_CRUISE;
    float goal=cruise;
    reason="CRUISE";
    bool mid_lane_echo=transfer && straight.travelling_echo &&
                       current<length-ENTRY_MAP_TOL_MM-1400.f;
    if (!straight.braking && hit(front,now) && !mid_lane_echo) {
        /* An unexpected real obstacle still limits approach speed. A
           repeated mid-field return alone cannot latch terminal braking. */
        float delay=.32f+(now-front->stamp_ms)*.001f+.05f;
        goal=braking_speed(front->mm-FRONT_STOP,cruise,STRAIGHT_DECEL,delay);
        if (goal<cruise) reason="FRONT CLEARANCE";
    }
    if (straight.braking) {
        reason="LINEAR BRAKE";
        goal=55.f;
        if (!fresh || remaining<=70.f) {
            reason=fresh ? "FINAL GAP" : "WAIT FRONT";
            /* Prediction brings the car to rest if range drops out. Only
               fresh optical measurements can declare the 75 mm finish. */
            goal=fresh ? clamp(1.35f*remaining,-35.f,55.f) : clamp(remaining,0.f,55.f);
            if (goal<0 && current<40.f) goal=0;
        }
    }
    if (!fresh && !mapped_hold && current>length-350.f)
        goal=fminf(goal,brake_limit(length-current,cruise));

    if (transfer) {
        /* Prepare for the earliest surveyed end. Update from the front
           optical window as soon as the end is in map range. */
        bool plan_wall=(paired && near_end) || mapped_hold;
        float room=plan_wall ? remaining : length-ENTRY_MAP_TOL_MM-current;
        float planned=braking_speed(room,cruise,800.f,.48f);
        bool blind_entry=mission==ARC_FIRST && !hit(front,now) && !mapped_hold;
        if (!near_end && !blind_entry && (!paired || front->mm>245.f)) planned=fmaxf(planned,65.f);
        if (blind_entry && planned<1.f) reason="WAIT CH0";
        if (straight.braking && plan_wall)
            goal=remaining>40.f ? planned : clamp(1.65f*remaining,-28.f,65.f);
        else goal=fminf(goal,planned);
        if (mapped_hold && hit(front,now) && !paired)
            goal=fminf(goal,braking_speed(front->mm-52.f,cruise,STRAIGHT_DECEL,
                       .32f+(now-front->stamp_ms)*.001f+.05f));
        if (edge_fix || ridge_guide) {
            /* With CH0 intermittent, repeated observations of the *last*
               ridge guarantee at least one headland depth beyond the last
               side hit on the mapped field. Slow through the edge itself
               to keep its optical bracket short. */
            float bound=edge_fix ? edge_target :
                straight.edge.last_near-straight.edge.beam_pad+bus.nav.headland
                -bus.nav.sensor_offset[NAV_FRONT]-FRONT_STOP;
            goal=braking_speed(bound-current,edge_fix ? 350.f : 205.f,800.f,.34f);
            reason=edge_fix ? "CH7 EDGE APPROACH" : "TRACK LAST RIDGE";
            if (hit(front,now)) {
                float front_cap=braking_speed(front->mm-FRONT_STOP,cruise,STRAIGHT_DECEL,
                                             .32f+(now-front->stamp_ms)*.001f+.05f);
                goal=fminf(goal,front_cap);
            }
        }
        if (current>length+ENTRY_MAP_TOL_MM) {finish("NO END FIX",false); return;}
    }
    if (fabsf(yaw_error)>=10.f) { goal=0; reason="ALIGN"; }
    bool at_gap=fresh && hit(front,now) && front->stamp_ms==straight.fix_ms &&
                fabsf(front->mm-FRONT_STOP)<=4.f && fabsf(remaining)<=6.f;
    if (hit(left,now)) {
        int mm=(int)left->mm;
        if (straight.min_left<0 || mm<straight.min_left) straight.min_left=mm;
    }
    float v_away=-(sa*in->vx_mm_s+ca*in->vy_mm_s);
    /* Staggered wheel-speed replies can mimic lateral slip under acceleration. */
    if (row_wheels.ready && now-row_wheels.oldest_ms<=bus.c.fresh_ms)
        v_away=-(sa*row_wheels.forward_mm_s+ca*row_wheels.left_mm_s);
    float normal_now=-in->y_mm+v_away*(in->odom_age_ms*.001f);
    float right=follow_side(&straight.side,left,now,normal_now,v_away,true);
    /* Enter the cross row already moving sideways. The far headland is
       400 mm deep: only start the sweep once the trailing outer corner has
       cleared the ridge, taking the measured gyro yaw into account. */
    bool rolling_end=mission==ARC_FIRST && ((straight.braking && near_end) || edge_fix);
    if (rolling_end) {
        float window_gap=edge_fix ? gap_lower : remaining+FRONT_STOP;
        float sensor_offset=bus.nav.sensor_offset[NAV_FRONT];
        float centre_gap=(sensor_offset+window_gap)*ca;
        if (hit(front,now))
            centre_gap=fmaxf(centre_gap,(sensor_offset+front->mm)*ca);
        float reserve=edge_fix ? current-straight.edge.high-rear_extent-bus.nav.margin :
                      bus.nav.headland-centre_gap-rear_extent-bus.nav.margin;
        const NavRange *side=&r[NAV_RIGHT];
        bool side_blocked=hit(side,now) && side->mm<150.f;
        bool clear=(mapped_hold || edge_fix) && fabsf(yaw_error)<=6.f && reserve>0.f && !side_blocked;
        if (clear) {
            /* Geometric permission is binary. Time-domain slew below
               already makes speed continuous: a second, distance-based
               smoothstep used to suppress it for most of the opening. */
            right=fmaxf(right,285.f);
            reason=edge_fix ? "EDGE BLEND RIGHT" : "ENTRY BLEND RIGHT";
        } else if (side_blocked) right=0.f;
        /* The right leg can absorb the last few mm of forward motion.
           Carry the actual slewed commands rather than forcing a zero batch
           and waiting for four separate standstill replies. */
        float live_gap=hit(front,now) ?
            at_ray(in,front,along)+front->mm-current : window_gap;
        float conservative_gap=fminf(live_gap,window_gap);
        float f=fmaxf(0.f,fmaxf(along,speed));
        /* Transfer as soon as the remaining forward motion can decay
           inside the available front clearance. The transverse controller
           receives its velocity ramp intact. */
        float coast=.22f*f+f*f/(2.f*190.f);
        if (clear && (fresh || edge_fix) && f<=72.f && speed>=-15.f &&
            window_gap<=148.f && conservative_gap>=52.f+coast) {
            float carry_f=speed;
            float carry_r=straight.right+clamp(right-straight.right,-480.f*dt,480.f*dt);
            drive_field(carry_f,-carry_r,turn,ca,sa,now);
            arc.exit_front=(int)lroundf(window_gap);
            arc.exit_right_speed=(int)lroundf(carry_r);
            entry_peak_mm_s=(int)straight.peak;
            entry_exit_mm_s=(int)lroundf(along);
            record_step(front,now);
            begin_step(2,in);
            arc.row.speed=arc.right=carry_r;
            arc.row.forward_trim=arc.forward=carry_f;
            arc.row.right_accel=clamp((right-carry_r)/fmaxf(dt,.001f),-480.f,480.f);
            arc.row.trim_accel=clamp(straight.accel,-190.f,55.f);
            arc.row.forward_origin=current+fminf(coast,fmaxf(0.f,conservative_gap-FRONT_STOP));
            row_turn=turn;
            reason=edge_fix ? "EDGE TO RIGHT" : "ENTRY TO RIGHT"; report(now);
            return;
        }
    }
    /* Once stopped in the arrival band, optical jitter of a few mm must
       not restart the wheels while waiting for their CAN feedback. */
    if (transfer && !rolling_end && zero_started && (!fresh || !hit(front,now))) {
        send_zero(now); reason="WAIT FRONT"; return;
    }
    bool hold_gap=transfer && zero_started && fresh && hit(front,now) &&
                  fabsf(front->mm-FRONT_STOP)<=7.f && fabsf(remaining)<=9.f;
    if (!rolling_end && (at_gap || hold_gap)) {
        reason="SETTLING"; straight.right=0;
        send_zero(now);
        if (!transfer) {
            if (stationary(in,rate)) finish("FRONT75",true);
            return;
        }
        if (bus.sync_zero || !bus.batch_submitted) {zero_started=false;return;}
        if (!zero_started) { zero_started=true; zero_ms=now; return; }
        if (in->peak_wheel_mm_s>5.f || fabsf(rate)>2.f) return;
        for (unsigned w=0;w<NAV_WHEEL_COUNT;++w)
            if ((int32_t)(bus.speed_ms[w]-zero_ms)<=0) return;
        if (!near_end) {finish("EARLY WALL",false);return;}
        /* The far end of this furrow starts outside CH7's useful range.
           Handoff is determined by the front stop and wheel feedback. */
        arc.exit_front=(int)front->mm; arc.exit_right_speed=0;
        record_step(front,now); begin_step(2,in);
        reason="FRONT75 TO RIGHT"; report(now);
        return;
    }
    zero_started=false;
    float slew=rolling_end ? 480.f : 350.f;
    straight.right+=clamp(right-straight.right,-slew*dt,slew*dt);
    update_straight_speed(goal,dt);
    drive_field(speed,-straight.right,turn,ca,sa,now);
}
/* Positive left_cmd increases clearance from the right wall. */
static void ease_reverse_lateral(float goal,float dt) {
    float old=reverse_leg.left_cmd;
    float desired=clamp(14.f*(goal-old),-450.f,650.f);
    reverse_leg.left_accel+=clamp(desired-reverse_leg.left_accel,-5000.f*dt,5000.f*dt);
    float next=old+reverse_leg.left_accel*dt;
    if ((next-goal)*(old-goal)<=0.f) {
        reverse_leg.left_cmd=goal;
        reverse_leg.left_accel=0;
    } else reverse_leg.left_cmd=next;
}
static void reverse_run(const NavInput *in,const NavRange r[4],float current,float along,float towards_right,
                        float rate,float turn,float ca,float sa,float dt) {
    uint32_t now=in->now_ms;
    const NavRange *right=&r[NAV_RIGHT], *rear=&r[NAV_REAR];
    float left_now=in->y_mm-towards_right*(in->odom_age_ms*.001f);
    if (hit(right,now)) {
        if (!reverse_leg.min_right || right->mm<reverse_leg.min_right) {
            reverse_leg.min_right=(unsigned)right->mm;
            reverse_leg.at_min_mm=(int)lroundf(current);
        }
    }
    float remaining=REVERSE_MM-current;
    if (along>reverse_leg.peak_back) reverse_leg.peak_back=(unsigned)along;
    float goal=braking_speed(remaining,THREE_LEG_CRUISE,950.f,.30f);
    if (remaining<35.f) goal=clamp(2.f*remaining,-22.f,goal);
    reason="REVERSE";
    if (goal>0.f && hit(rear,now)) {
        float age=(now-rear->stamp_ms+50u)*.001f;
        float room=rear->mm-42.f-fmaxf(along,0.f)*age;
        goal=fminf(goal,braking_speed(room,THREE_LEG_CRUISE,950.f,.32f));
    }
    /* Shed incoming lateral speed before asking for motion towards the
       right wall. Starting the longitudinal acceleration does not wait. */
    if (now-reverse_leg.turn_ms>=350u && towards_right<25.f)
        reverse_leg.lateral_caught=true;
    float away=follow_side(&reverse_leg.side,right,now,left_now,-towards_right,reverse_leg.lateral_caught);
    if (!reverse_leg.lateral_caught && reverse_leg.side.gap_now<120.f)
        away=fmaxf(away,clamp(.8f*towards_right,0.f,70.f));
    if (reverse_leg.side.frames && now-reverse_leg.side.stamp<=450u) {
        float gap=reverse_leg.side.gap_now;
        if (gap<RIGHT_CLEARANCE) reason="YIELD LEFT";
        float shortfall=clamp((RIGHT_CLEARANCE-gap)/20.f,0.f,1.f);
        if (goal>0.f) goal*=1.f-.55f*shortfall*shortfall;
        /* Only near the physical outside corner reduce longitudinal travel.
           The window is inset 20 mm at zero yaw on this chassis. */
        float inset=.5f*(bus.nav.body_width*ca+bus.nav.body_length*fabsf(sa))
                    -bus.nav.sensor_offset[NAV_RIGHT]*ca;
        float body_room=gap*ca-inset;
        if (gap<RIGHT_CLEARANCE && body_room<28.f) {
            float cap=THREE_LEG_CRUISE*clamp((body_room-12.f)/16.f,0.f,1.f);
            goal=clamp(goal,-cap,cap);
        }
    }
    if (fabsf(yaw_error)>=9.f) { goal=away=0.f; reason="ALIGN"; }
    /* When within tolerance use real wheel positions, including a fresh
       group after the zero command. If it coasts outside, reacquire gently. */
    float band=zero_started ? 5.f : 3.f;
    if (fabsf(REVERSE_MM-progress)<=band && fabsf(along)<15.f && fabsf(speed)<15.f) {
        send_zero(now); reason="REVERSE SETTLING";
        if (stopped_on_encoders(in,rate)) finish("REVERSE700",true);
        return;
    }
    zero_started=false;
    ease_reverse_lateral(away,dt);
    update_straight_speed(goal,dt);
    drive_field(speed,-reverse_leg.left_cmd,turn,ca,sa,now);
}
static void dock_entry(const NavInput *in,const NavRange r[4],float along,float rate,
                       float turn,float ca,float sa,float dt) {
    uint32_t now=in->now_ms;
    if (!entry.coast_done) {
        reason="ENTRY COAST"; send_zero(now);
        if (stationary(in,rate)) { entry.coast_done=true; zero_started=false; }
        return;
    }
    const NavRange *front=&r[NAV_FRONT];
    if (!hit(front,now) || front->stamp_ms!=entry.fix_ms) {
        reason="WAIT FRONT WALL"; send_zero(now); zero_started=false; return;
    }
    float projected=(front->mm+bus.nav.sensor_offset[NAV_FRONT])*ca;
    float error=projected-bus.nav.sensor_offset[NAV_FRONT]-105.f;
    if (fabsf(yaw_error)>=5.f) {
        reason="ALIGN"; speed=0; zero_started=false; drive_field(0,0,turn,ca,sa,now); return;
    }
    if (fabsf(error)>15.f) {
        zero_started=false;
        if (error<0 && hit(&r[NAV_REAR],now) && r[NAV_REAR].mm<65.f) {
            reason="CHECK REAR"; send_zero(now); return;
        }
        float correction=clamp(.85f*error,-45.f,65.f);
        speed+=clamp(correction-speed,-500.f*dt,500.f*dt);
        reason="ENTRY SET GAP"; drive_field(speed,0,turn,ca,sa,now); return;
    }
    send_zero(now);
    reason="ENTRY AT WALL";
    if (!stationary(in,rate)) return;
    if (hit(&r[NAV_RIGHT],now) && r[NAV_RIGHT].mm<100.f) { reason="CHECK RIGHT OPENING"; return; }
    entry_exit_mm_s=(int)along;
    record_step(front,now);
    begin_step(step+1,in);
    reason="ENTRY STOP TO RIGHT"; report(now);
}
/* Range can pause the route when a flank runs out of clearance. The
   heading loop still only sees the IMU. Include the corner swept by yaw. */
static bool flank_blocked(const NavRange r[4],uint32_t now,float yaw) {
    bool longitudinal=front_dir!=0;
    for (unsigned i=0;i<2;++i) {
        unsigned f=longitudinal ? (i?NAV_RIGHT:NAV_LEFT) : (i?NAV_REAR:NAV_FRONT);
        const NavRange *s=&r[f];
        uint32_t previous=flank[i].stamp;
        if (!new_sample(s,&flank[i].stamp)) continue;
        if (s->stamp_ms-previous>FRESH_MS || !hit(s,now)) flank[i].count=0;
        if (!hit(s,now)) continue;
        float half=(longitudinal?bus.nav.body_width:bus.nav.body_length)*.5f;
        float other=(longitudinal?bus.nav.body_length:bus.nav.body_width)*.5f;
        float inset=half-bus.nav.sensor_offset[f]+other*tanf(fminf(fabsf(yaw),15.f)*.01745329252f);
        bool change=flank[i].hold ? s->mm>inset+35.f : s->mm<inset+18.f;
        if (!change) flank[i].count=0;
        else if (++flank[i].count>=2) { flank[i].hold=!flank[i].hold; flank[i].count=0; }
    }
    return flank[0].hold || flank[1].hold;
}
/* Encoder yaw uses the inverse of nav_mix: (-FL + FR - RL + RR)/(4*k).
   snapshot contains one complete, sign-corrected position poll. Read it
   before base_nav_feedback consumes pos_mask. No repeated integration
   of the last speed when a CAN response is late. */
static bool ridge_guided(void) {
    return (mission==BASE_JOG && patrol.have_line) || (mission==ROW220 && !patrol.open_field);
}
static bool drive_heading(uint32_t now,float dt,float *yaw,float *rate) {
    bool gyro=wit_imu_yaw_fresh(&imu,now,300);
    bool strict_jog=mission==BASE_JOG && patrol.have_line && patrol.jog_rolling_profile;
    bool gyro_rate=wit_imu_gyro_fresh(&imu,now,strict_jog?120u:150u);
    if (mission!=ARC_FIRST && mission!=RIGHT_ONLY && mission!=SHUTTLE && !(mission==ROW220 && patrol.open_field)) {
        if (!gyro) return false;
        if (!have_yaw) { yaw0=imu.sample.yaw_deg; have_yaw=true; }
        *rate=gyro_rate ? imu.sample.gyro_z_dps : 0.f;
        if (ridge_guided()) {
            if (!gyro_rate && have_yaw_rate && wit_imu_yaw_fresh(&imu,now,150u)) *rate=sampled_yaw_rate;
            /* When IMU runs its 30 Hz Butterworth at 500/1000 Hz, use 22 ms rate LPF to suppress roller buzz without lag. */
            float tau=(gyro_rate && imu.filter_active) ? .022f : .040f;
            heading.rate+=(*rate-heading.rate)*dt/(tau+dt);
            *rate=heading.rate;
            *yaw=wit_imu_wrap_deg(imu.sample.yaw_deg-yaw0+*rate*fminf(.040f,(now-imu.sample.yaw_ms)*.001f));
            return true;
        }
        *yaw=wit_imu_wrap_deg(imu.sample.yaw_deg-yaw0+*rate*((now-imu.sample.yaw_ms)*.001f));
        return true;
    }
    if (bus.mode==BASE_CYCLE && bus.pos_mask==15u &&
        (!heading.wheel_reference || bus.sample_ms!=heading.wheel_ms)) {
        const int64_t *w=bus.snapshot;
        int64_t counts=(w[NAV_FR]-w[NAV_FL])+(w[NAV_RR]-w[NAV_RL]);
        if (heading.wheel_reference) {
            float seconds=(bus.sample_ms-heading.wheel_ms)*.001f;
            float degrees=(float)(counts-heading.previous_counts)*
                          (180.f*bus.nav.wheel_diameter/(4.f*base_pos_per_rev(&bus)*bus.nav.k_mm));
            heading.wheel_yaw=wit_imu_wrap_deg(heading.wheel_yaw+degrees);
            heading.wheel_rate+=(degrees/seconds-heading.wheel_rate)*seconds/(.065f+seconds);
        }
        heading.previous_counts=counts;
        heading.wheel_ms=bus.sample_ms;
        heading.wheel_reference=true;
    }
    bool wheels=bus.mode==BASE_CYCLE && heading.wheel_reference && now-heading.wheel_ms<=bus.c.fresh_ms;
    if (!gyro && !wheels) return false;
    /* On the open floor, a slipping wheel's inferred turn can oppose actual
       body rotation. With angle-only IMU output, consecutive 0x53 frames
       still provide a ground-referenced yaw rate. A fresh 0x52 takes priority. */
    bool angle_pair=mission==ROW220 && patrol.open_field && have_yaw_rate && gyro;
    bool angle_rate=angle_pair && wit_imu_yaw_fresh(&imu,now,150u);
    bool imu_rate_valid=gyro_rate || angle_rate;
    float imu_rate=gyro_rate ? imu.sample.gyro_z_dps : sampled_yaw_rate;
    /* Between wheel groups, predict only the first 40 ms from the last
       timestamp. Returning gyro observations correct the wrapped offset
       gradually without re-zeroing an established departure reference. */
    float wheel=heading.wheel_yaw;
    if (wheels) wheel+=heading.wheel_rate*fminf(.040f,(now-heading.wheel_ms)*.001f);
    float estimated=wit_imu_wrap_deg(wheel+heading.alignment);
    if (gyro) {
        float age=(now-imu.sample.yaw_ms)*.001f;
        float absolute=imu.sample.yaw_deg+((gyro_rate || angle_pair) ? imu_rate*fminf(age,.15f) : 0.f);
        if (!have_yaw) { yaw0=wit_imu_wrap_deg(absolute-estimated); have_yaw=true; }
        float correction=wit_imu_wrap_deg(absolute-yaw0-estimated);
        if (heading.wheel_only) heading.relocking=true;
        if (fabsf(correction)<=.3f) heading.relocking=false;
        float step=heading.relocking ? clamp(correction,-24.f*dt,24.f*dt) : correction;
        heading.alignment=wit_imu_wrap_deg(heading.alignment+step);
        estimated=wit_imu_wrap_deg(estimated+step);
    }
    float target_rate=imu_rate_valid ? imu_rate : wheels ? heading.wheel_rate : 0.f;
    heading.rate+=(target_rate-heading.rate)*dt/(.040f+dt);
    heading.wheel_only=!gyro;
    *yaw=estimated;
    *rate=heading.rate;
    return true;
}
static void shuttle_run(const NavInput *in,const NavRange r[4],float vf,float vl,
                        float turn,float ca,float sa,float dt) {
    uint32_t now=in->now_ms;
    int dir=trial.dir;
    float lateral=-dir*vl;
    float x=in->x_mm+vf*in->odom_age_ms*.001f;
    float y=in->y_mm+vl*in->odom_age_ms*.001f;
    if (trial.waiting) {
        reason="ROUND WAIT"; speed=trial.vel=trial.fwd=trial.sent=0;
        drive_field(0,0,0,ca,sa,now);
        if (trial.released) {
            trial.waiting=trial.released=false;
            trial.bias[0]=trial.bias[1]=0.f;
            begin_trial_leg(now,1,x,y);
            arc.row.departed_dock=true;
            if (hit(&r[NAV_FRONT],now) && fabsf(r[NAV_FRONT].mm-75.f)<=8.f) {
                trial.stats.wall_reference=r[NAV_FRONT].mm*ca;
                arc.row.align_front=false;
            }
        }
        return;
    }
    NavRange rays[4];
    memcpy(rays,r,sizeof rays);
    unsigned dest_face=dir<0 ? NAV_LEFT : NAV_RIGHT;
    rays[NAV_RIGHT]=r[dest_face];
    rays[NAV_LEFT]=r[dir<0 ? NAV_RIGHT : NAV_LEFT];
    const NavRange *dest=&rays[NAV_RIGHT];
    trial.vel=lateral; trial.fwd=vf;
    if (trial.resume_align) {
        /* K0 can be pressed in mid-aisle following a genuine heading trip.
           Rotate only where the outer wheel corners have a clear sweep. */
        float angle=fabsf(yaw_error);
        if (!wit_imu_yaw_fresh(&imu,now,180u)) { reason="KEY WAIT IMU"; send_zero(now); return; }
        if (angle>2.5f) {
            float sweep=14.f+190.f*sinf(fminf(angle,90.f)*.017453293f);
            bool room=true;
            for (unsigned i=0;i<4;++i) room=room && hit(&r[i],now) && r[i].mm>sweep;
            reason=room ? "KEY ALIGN" : "KEY CHECK CLEARANCE";
            drive_field(0,0,room ? clamp(turn,-8.f,8.f) : 0.f,ca,sa,now);
            return;
        }
        trial.resume_align=false;
    }
    bool front_live=hit(&r[NAV_FRONT],now);
    bool front_in=front_live && fabsf(r[NAV_FRONT].mm-75.f)<=5.f;
    if (r[NAV_FRONT].stamp_ms!=trial.front_stamp) {
        uint32_t elapsed=r[NAV_FRONT].stamp_ms-trial.front_stamp;
        trial.front_stamp=r[NAV_FRONT].stamp_ms;
        if (!front_in || elapsed>230u) trial.front_hits=0;
        if (front_in && trial.front_hits<3) ++trial.front_hits;
        if (front_live && r[NAV_FRONT].mm<250.f) {
            ++trial.stats.front_samples;
            trial.stats.front_error_sum+=(unsigned)fabsf(r[NAV_FRONT].mm-75.f);
            float wall_distance=r[NAV_FRONT].mm*ca;
            if (!trial.stats.wall_reference && front_in) trial.stats.wall_reference=wall_distance;
            if (trial.stats.wall_reference && trial.stats.cruising && r[NAV_FRONT].mm>=40.f &&
                (!hit(dest,now) || dest->mm>350.f)) {
                float off=wall_distance-trial.stats.wall_reference;
                trial.stats.wall_sum2+=off*off;
                trial.stats.wall_peak=fmaxf(trial.stats.wall_peak,fabsf(off));
                ++trial.stats.wall_samples;
            }
        }
    }
    if (!front_in) trial.front_hits=0;
    bool front_ready=front_in && trial.front_hits>=2u && fabsf(vf)<22.f && fabsf(yaw_error)<2.f;
    if (front_ready) arc.row.align_front=false;
    if (-dir*(y-trial.start_y)>3800.f) { finish("NO END WALL",false); return; }
    if (fabsf(yaw_error)>10.f) {
        float direct=wit_imu_wrap_deg(imu.sample.yaw_deg-yaw0);
        if (!trial.heading_pending) {
            char msg[144];
            snprintf(msg,sizeof msg,"YAW CHECK t=%lu fused=%d imu=%d age=%lu wheels=%u gyro_rate=%d\r\n",
                (unsigned long)now,(int)(yaw_error*-100.f),(int)(direct*100.f),
                (unsigned long)(now-imu.sample.yaw_ms),heading.wheel_only,(int)(imu.sample.gyro_z_dps*100.f));
            platform_uart_write(msg);
            trial.heading_pending=true;
        }
        if (wit_imu_yaw_fresh(&imu,now,180) && imu.sample.yaw_ms!=trial.heading_stamp) {
            if (now-trial.heading_stamp>250u) trial.heading_hits=0;
            trial.heading_stamp=imu.sample.yaw_ms;
            trial.heading_hits=fabsf(direct)>10.f ? trial.heading_hits+1u : 0u;
        }
        if (trial.stats.rolling && fabsf(lateral)<=12.f) {
            trial.stats.pending_pause=true; trial.stats.rolling=false;
        }
        if (trial.heading_hits>=2u) {finish("HEADING",false); return;}
        /* Slow to a stop immediately on a suspect yaw. Do not resume on a
           stale measurement or convert encoder-only slip into a latched fault. */
        reason="VERIFY YAW";
        arc.row.speed=arc.row.right_accel=0.f;
        send_zero(now);
        return;
    }
    if (trial.heading_pending && !wit_imu_yaw_fresh(&imu,now,180)) {
        reason="VERIFY YAW"; send_zero(now); return;
    }
    trial.heading_pending=false;
    trial.heading_hits=0;
    float cmd=0,normal=0;
    bool landed=arc_row_tick(&arc.row,in,rays,-dir*in->y_mm,in->x_mm,lateral,vf,dt,&cmd,&normal);
    if (arc.row.checking_end && !arc.row.restart_issued && arc.row.suspect_frames>=3u &&
        now-arc.row.suspect_since>=450u && in->peak_wheel_mm_s<=12.f) {
        rows_laser_restart_channel(dest_face);
        arc.row.restart_issued=true;
    }
    const NavRange *opposite_ray=&r[dir>0?NAV_LEFT:NAV_RIGHT];
    if (cmd<0 && hit(opposite_ray,now) && opposite_ray->mm<60.f) cmd=0;
    reason=arc.row.align_front ? "FRONT ALIGN" : arc.row.reason;
    LegStats *s=&trial.stats;
    /* Each restart after a mid-leg near-standstill counts once. The last
       halt at the requested wall has no restart and is not a pause. */
    if (lateral>=80.f) {
        if (s->pending_pause) ++s->pauses;
        s->pending_pause=false;
        s->rolling=true;
    } else if (s->rolling && lateral<=12.f) {
        s->pending_pause=true;
        s->rolling=false;
    }
    float cross=fabsf(x-trial.start_x);
    s->cross_peak=fmaxf(s->cross_peak,cross);
    unsigned yc=(unsigned)lroundf(100.f*fabsf(yaw_error));
    if (yc>s->yaw_peak) s->yaw_peak=yc;
    if (trial.series && wit_imu_yaw_fresh(&imu,now,200u)) {
        s->yaw_sum2+=yaw_error*yaw_error; ++s->yaw_samples;
    }
    if (lateral>.65f*row_tune.cruise) s->cruising=true;
    if (s->cruising && (!hit(dest,now) || dest->mm>350.f)) {
        ++s->ticks; s->sum_v+=lateral; s->sum_v2+=lateral*lateral; s->sum_f2+=vf*vf;
        count_row_low(lateral,&s->moving,&s->slow);
        if (trial.series && row_wheels.oldest_ms!=s->wheel_stamp) {
            uint32_t elapsed=row_wheels.oldest_ms-s->wheel_stamp;
            if (s->wheel_stamp && elapsed>=15u && elapsed<=200u) {
                float delta=(lateral-s->previous_v)*100.f/elapsed;
                s->dv_sum2+=delta*delta; ++s->dv_count;
            }
            s->wheel_stamp=row_wheels.oldest_ms; s->previous_v=lateral;
        }
        const NavRange *f=&r[NAV_FRONT], *b=&r[NAV_REAR];
        if (trial.series && hit(f,now) && hit(b,now) && f->mm<=180.f && b->mm<=180.f &&
            f->stamp_ms!=s->front_stamp && b->stamp_ms!=s->rear_stamp &&
            fabsf((float)(int32_t)(f->stamp_ms-b->stamp_ms))<=100.f) {
            s->front_stamp=f->stamp_ms; s->rear_stamp=b->stamp_ms;
            s->balance_sum+=(unsigned)lroundf(fabsf(f->mm-b->mm)); ++s->pairs;
        }
    } else s->wheel_stamp=0;
    if (landed) {
        trial.dest_mm=(int)dest->mm;
        if (!trial.align_ms) trial.align_ms=now;
        cmd=0;
        reason="END ALIGN";
        if (trial.series && front_in) {
            normal=0;
            if (fabsf(yaw_error)<.65f) turn=0;
        }
        bool settled=!trial.series || (in->peak_wheel_mm_s<=12.f &&
                     (int32_t)(row_wheels.oldest_ms-trial.align_ms)>0);
        if (now-trial.align_ms>=50u && front_ready && settled) {
            if (trial.series && !trial.leg) {
                trial.waiting=true; trial.released=trial.manual; reason="ROUND WAIT";
                drive_field(0,0,0,ca,sa,now);return;
            }
            float mean=s->ticks?s->sum_v/s->ticks:0.f;
            TrialResult *res=&trial.latest[(trial.leg-1u)%40u];
            *res=(TrialResult){.seq=trial.leg,.dir=dir,.ms=now-trial.started_ms,.mean=(unsigned)fmaxf(0,mean),
                .jitter=s->ticks?(unsigned)sqrtf(fmaxf(0.f,s->sum_v2/s->ticks-mean*mean)):0,
                .normal=s->ticks?(unsigned)sqrtf(s->sum_f2/s->ticks):0,.yaw=s->yaw_peak,
                .cross=(unsigned)s->cross_peak,.lows=s->slow,.turns=arc.row.reversals,.pauses=s->pauses,
                .holds=arc.row.front_holds+arc.row.rear_holds,.wall=trial.dest_mm,.end_front=(int)r[NAV_FRONT].mm,
                .front_mae=s->front_samples?(int)(s->front_error_sum/s->front_samples):-1,
                .yaw_rms=s->yaw_samples?(unsigned)lroundf(100.f*sqrtf(s->yaw_sum2/s->yaw_samples)):0,
                .rough=s->dv_count?(unsigned)lroundf(sqrtf(s->dv_sum2/s->dv_count)):0,.body_samples=s->dv_count,
                .line_rms=s->wall_samples?(unsigned)lroundf(sqrtf(s->wall_sum2/s->wall_samples)):0,
                .line_peak=(unsigned)lroundf(s->wall_peak),.line_frames=s->wall_samples,
                .balance=s->pairs?(unsigned)lroundf((float)s->balance_sum/s->pairs):0,.pairs=s->pairs,
                .end_yaw=(int)lroundf(-100.f*yaw_error),.stop_wheel=(unsigned)ceilf(in->peak_wheel_mm_s)};
            print_leg(res);
            if (trial.series) {
                print_metrics(res);
                if (trial.manual) {
                    if (trial.partial) platform_uart_write("RESUMED LEG: remaining distance only\r\n");
                    trial.partial=false;
                    manual.done=trial.leg; save_manual(); report_manual();
                }
                if (trial.leg==2u*trial.pair_limit) {finish(trial.manual?"BATCH DONE":trial.pair_limit==10?"ROUND10":"ROUND20",true);return;}
                if (dir<0) {
                    trial.waiting=true; trial.released=trial.manual; reason="ROUND WAIT";
                    drive_field(0,0,0,ca,sa,now);return;
                }
            }
            trial.bias[dir>0]=arc.row.normal_bias;
            begin_trial_leg(now,-dir,x,y);
            arc.row.departed_dock=true;
            trial.stats.wall_reference=r[NAV_FRONT].mm*ca;
            /* The two fresh front frames which allowed this handoff apply
               to the new direction too. Do not dwell for a second pair. */
            arc.row.align_front=false;
            trial.front_stamp=r[NAV_FRONT].stamp_ms;
            trial.front_hits=2;
            normal=0;
        }
    } else trial.align_ms=0;
    speed=fabsf(cmd);
    trial.sent=cmd;
    drive_field(normal,-dir*cmd,turn,ca,sa,now);
}
static float course_heading_turn(float yaw,float rate,float dt,bool row_control,bool shuttle) {
    /* drive_heading already filters angular rate. Applying another LPF in
       the row delayed damping precisely when the corners swung at a flank. */
    float pd_turn=row_control ? -.001f*(row_tune.yaw_p*yaw+1.18f*row_tune.yaw_d*rate) : -4.f*yaw-.36f*rate;
    float yaw_limit=shuttle ? 20.f : (fabsf(yaw)>4.5f ? 18.f : 13.f);
    float yaw_slew=120.f;
    float low=row_control ? fmaxf(-yaw_limit,row_turn-yaw_slew*dt) : -16.f;
    float high=row_control ? fminf(yaw_limit,row_turn+yaw_slew*dt) : 16.f;
    bool stable=training.leg && speed>100.f && fabsf(rate)<3.f && fabsf(yaw)<1.5f &&
                patrol.ridge_limit>ROW_SCOUT_MM_S && patrol.optical_rate_valid;
    if (training.leg) training.steady_s=stable ? training.steady_s+dt : 0.f;
    if (speed>25.f && fabsf(yaw)<2.5f && fabsf(rate)<6.0f && (!training.leg || training.steady_s>=.20f)) {
        float delta_i=-1.4f*yaw*dt;
        float demand=pd_turn+trim;
        if (delta_i*(demand-clamp(demand,low,high))<=0.f)
            trim=clamp(trim+delta_i,-5.0f,5.0f);
    } else if (fabsf(yaw)>=3.5f || fabsf(rate)>=8.0f) {
        /* Hold restoring yaw bias during spikes; bleed fast if opposing recovery or pushing a swing. */
        float bleed=(trim*yaw>0.f || (fabsf(rate)>=8.0f && trim*rate>0.f)) ? 4.5f : 0.4f;
        trim+=clamp(-trim,-bleed*dt,bleed*dt);
    }
    if (training.leg && training.steady_s>=.20f) {
        training.trim_sum+=trim*dt;
        training.sample_s+=dt;
    }
    float turn=clamp(pd_turn+trim,low,high);
    if (row_control) row_turn=turn;
    return turn;
}
static float cap_lateral_turn(float turn,float along,float yaw) {
    if (fabsf(yaw)>4.5f) {
        float lim=fabsf(along)<20.f ? 22.f : 18.f;
        return clamp(turn,-lim,lim);
    }
    if (fabsf(along)<60.f) return clamp(turn,-8.f,8.f);
    float lat_mm_s=fabsf(along)/fmaxf(0.4f,bus.lateral_scale);
    /* Keep turn_mm_s <= 45% of lateral speed using exact k_mm so front/rear never deadlock. */
    float turn_cap=clamp(0.45f*lat_mm_s*57.29578f/fmaxf(120.f,bus.nav.k_mm),7.5f,13.f);
    return clamp(turn,-turn_cap,turn_cap);
}
static float guarded_lean_update(const NavRange ranges[4],uint32_t now,float dt) {
    bool front_fresh=ranges[NAV_FRONT].kind==NAV_HIT && now-ranges[NAV_FRONT].stamp_ms<=bus.nav.range_age_ms;
    float actual_lean=bus.od.x_mm-patrol.line_x;
    float lean_cap=front_fresh ? fmaxf(0.f,actual_lean+((float)ranges[NAV_FRONT].mm-20.f))
                               : patrol.lean_offset_mm;
    float safe_lean=clamp(patrol.lean_target_mm,0.f,fminf(80.f,lean_cap));
    patrol.lean_offset_mm+=clamp(safe_lean-patrol.lean_offset_mm,-80.f*dt,80.f*dt);
    return patrol.lean_offset_mm;
}
static float jog_ridge_normal_command(float line_error,float along,int direction,float limit,float dt) {
    float slip_ff=(direction<0 ? .095f : -.095f)*along;
    float kp=fabsf(line_error)>15.f ? 3.2f : 2.2f;
    float raw=slip_ff+kp*line_error-.20f*(row_forward_feedback-slip_ff);
    float target=clamp(raw,-limit,limit);
    float delta=row_tune.normal_accel*dt;
    return clamp(target,row_forward_command-delta,row_forward_command+delta);
}
static bool any_ridge_laser_fresh(const NavRange rays[4],uint32_t now) {
    for (unsigned face=NAV_FRONT;face<=NAV_REAR;++face) {
        if (rays[face].kind==NAV_HIT && rays[face].mm>0.f &&
            now-rays[face].stamp_ms<=bus.nav.range_age_ms)
            return true;
    }
    return false;
}
static void handle_untracked_ridge_move(const NavRange rays[4],uint32_t now,float dt) {
    if (!any_ridge_laser_fresh(rays,now)) {
        patrol.recenter_target=0.f; patrol.recenter_dir=patrol.gap_votes=0; patrol.gap_count=0;
        patrol.recenter_fraction=1.f;
        patrol.recenter_angle+=(-patrol.recenter_angle)*dt/(.09f+dt);
    }
    patrol.ridge_limit=ROW_SCOUT_MM_S;
}
static float recenter_forward_command(const RowPatrol *p,float along,float yaw) {
    float launch_scale=clamp(p->s/100.f,0.f,1.f);
    float angle=fabsf(p->recenter_angle);
    if (angle<0.2f && p->recenter_near_mm>=35.f) return 0.f;
    if (angle>13.f) launch_scale=fmaxf(launch_scale,0.75f);
    else if (angle>10.f) launch_scale=fmaxf(launch_scale,0.65f);
    float yaw_scale=p->jog_recenter ? clamp((5.8f-fabsf(yaw))/3.8f,.35f,1.f)
                                    : clamp((4.2f-fabsf(yaw))/2.2f,0.f,1.f);
    float urgent_min=p->recenter_near_mm<35.f ? clamp((35.f-p->recenter_near_mm)*2.0f,0.f,40.f) : 0.f;
    float base_pull=p->jog_recenter ? fminf(65.f,.34f*along) : (angle>12.f ? 48.f : fminf(42.f,.22f*along));
    float max_pull=fmaxf(base_pull,urgent_min);
    float forward=along*tanf(p->recenter_angle*.01745329252f)*launch_scale*yaw_scale;
    if (angle>9.f && along>=5.f && (p->jog_recenter || p->center_hold || (launch_scale>0.5f && yaw_scale>0.5f))) {
        float pull=(p->jog_recenter || p->center_hold) ? 4.f*(angle-9.f) : 24.f*angle/15.f;
        float min_pull=pull*launch_scale*yaw_scale;
        if (fabsf(forward)<min_pull) forward=copysignf(min_pull,p->recenter_angle);
    }
    if (urgent_min>0.f && angle>=0.2f && fabsf(forward)<urgent_min)
        forward=copysignf(urgent_min*yaw_scale,p->recenter_angle);
    if (angle>=0.2f) {
        forward-=0.18f*row_forward_feedback;
        if (forward*p->recenter_angle<0.f) forward=0.f;
    }
    return clamp(forward,-max_pull,max_pull);
}
static float cruise_velocity_trim(float along,float remaining,float yaw,bool active,float dt) {
    if (dt<=0.f) return 0.f;
    if (active && along>=60.f && patrol.velocity>=40.f && remaining>160.f &&
        fabsf(yaw)<2.2f && bus.speed_mask==15u) {
        float raw_err=along-patrol.velocity;
        float err=fabsf(raw_err)<=4.f ? 0.f : raw_err-copysignf(4.f,raw_err);
        cruise_vel_i=clamp(cruise_vel_i+0.35f*err*dt,-22.f,22.f);
        float max_trim=fminf(25.f,0.12f*along);
        return clamp(0.18f*err+cruise_vel_i,-max_trim,max_trim);
    }
    cruise_vel_i+=clamp(-cruise_vel_i,-60.f*dt,60.f*dt);
    return 0.f;
}
/* Clamp field-to-body projection to +/-8 deg so large yaw cannot zero-out leading wheels via sin(yaw). */
static void mix_lateral_command(float forward,float left,float yaw,float turn,float rpm[4]) {
    float proj_rad=clamp(yaw,-8.f,8.f)*.01745329252f;
    float pc=cosf(proj_rad),ps=sinf(proj_rad);
    nav_mix(&bus.nav,pc*forward+ps*left,(pc*left-ps*forward)/bus.lateral_scale,turn,rpm);
}
static float cap_jog_turn(float turn,float forward,float left,float yaw,float correction_share) {
    float rad=clamp(yaw,-8.f,8.f)*.01745329252f;
    float ca=cosf(rad),sa=sinf(rad);
    float normal=fabsf(ca*forward+sa*left);
    float lateral=fabsf(ca*left-sa*forward)/bus.lateral_scale;
    /* Normal and yaw share the wheel-speed budget so neither cancels a wheel. */
    float cap=fmaxf(0.f,correction_share*lateral-normal)*57.29578f/bus.nav.k_mm;
    return clamp(turn,-cap,cap);
}
static void apply_lateral_wheel_guard(float rpm[4],int direction,float dt,uint32_t now) {
    if (!direction) return;
    float max_rpm=145.f;
    float target_scale=1.f;
    float worst_over=0.f;
    for (unsigned i=0;i<4;++i) {
        float want=fabsf(rpm[i]);
        if (want>max_rpm) target_scale=fminf(target_scale,max_rpm/want);
        if ((bus.speed_mask&(1u<<i)) && (uint32_t)(now-bus.speed_ms[i])<=bus.c.fresh_ms) {
            float actual_signed=rpm[i]>=0.f ? bus.speed_rpm[i] : -bus.speed_rpm[i];
            if (actual_signed-want>worst_over) worst_over=actual_signed-want;
            if (want>60.f) {
                float actual=fabsf(bus.speed_rpm[i]);
                float lead=60.f+20.f*clamp(actual/45.f,0.f,1.f);
                float cap=fmaxf(60.f,actual+lead);
                if (want>cap) target_scale=fminf(target_scale,cap/want);
            }
        }
    }
    if (worst_over>35.f) {
        float slip_scale=clamp(1.f-0.010f*(worst_over-35.f),0.70f,1.f);
        target_scale=fminf(target_scale,slip_scale);
    }
    if (dt>0.f) {
        wheel_guard_scale+=clamp(target_scale-wheel_guard_scale,-4.0f*dt,3.0f*dt);
        wheel_guard_scale=clamp(wheel_guard_scale,0.15f,1.f);
    } else {
        wheel_guard_scale=clamp(target_scale,0.15f,1.f);
    }
    if (wheel_guard_scale<1.f) {
        for (unsigned i=0;i<4;++i) rpm[i]*=wheel_guard_scale;
    }
    if (dt<=0.f) return;
    /* Algorithm A: 4-wheel vector-proportional jerk-limited S-curve for 1M X drives. */
    if (!wheel_cmd_active) {
        memset(wheel_cmd_rpm,0,sizeof wheel_cmd_rpm);
        wheel_vec_rate=0.f;
        wheel_cmd_active=true;
    }
    float delta_max=0.f;
    bool any_accel=false;
    for (unsigned i=0;i<4;++i) {
        float d=fabsf(rpm[i]-wheel_cmd_rpm[i]);
        if (d>delta_max) delta_max=d;
        if (fabsf(rpm[i])>fabsf(wheel_cmd_rpm[i]) && rpm[i]*wheel_cmd_rpm[i]>=0.f)
            any_accel=true;
    }
    bool fine_mode=mission==ROW220 && patrol.fine_since!=0u;
    bool approach_mode=mission==ROW220 && patrol.phase==RW_APPROACH;
    bool braking=!any_accel && (delta_max>=0.8f || approach_mode || (mission==BASE_JOG && jog_end_coast));
    bool launching=mission==BASE_JOG && patrol.jog_manual_launch && !jog_tracking.launch_released;
    float max_a=fine_mode ? 380.f : (braking ? 520.f : (any_accel ? (launching ? 130.f : 240.f) : 240.f));
    float jerk=fine_mode ? 4000.f : (braking ? 4500.f : (launching ? 700.f : 1500.f));
    float target_rate=fminf(max_a,sqrtf(2.f*jerk*delta_max));
    wheel_vec_rate=clamp(target_rate,wheel_vec_rate-jerk*dt,wheel_vec_rate+jerk*dt);
    float max_step=fmaxf(0.f,wheel_vec_rate)*dt;
    float ratio=(delta_max>max_step && delta_max>1e-4f) ? (max_step/delta_max) : 1.f;
    for (unsigned i=0;i<4;++i) {
        wheel_cmd_rpm[i]+=(rpm[i]-wheel_cmd_rpm[i])*ratio;
        rpm[i]=wheel_cmd_rpm[i];
    }
    /* Algorithm B: Zero-sum lag equalization + fast independent per-wheel overspeed damping. */
    bool sync_ready=bus.speed_mask==15u;
    for (unsigned i=0;i<4;++i) {
        if ((uint32_t)(now-bus.speed_ms[i])>bus.c.fresh_ms || fabsf(wheel_cmd_rpm[i])<6.f) {
            sync_ready=false; break;
        }
    }
    float alpha=dt/(0.08f+dt);
    float pos_lag[4]={0}, mean_lag=0.f;
    if (sync_ready) {
        for (unsigned i=0;i<4;++i) {
            float err_i=fabsf(wheel_cmd_rpm[i])-copysignf(1.f,wheel_cmd_rpm[i])*bus.speed_rpm[i];
            pos_lag[i]=clamp(err_i,0.f,25.f);
            mean_lag+=0.25f*pos_lag[i];
        }
    }
    for (unsigned i=0;i<4;++i) {
        float cmd_mag=fabsf(wheel_cmd_rpm[i]);
        float lim=0.12f*cmd_mag;
        float over_lim=0.50f*cmd_mag;
        if (sync_ready) {
            float target_sync=clamp(0.20f*(pos_lag[i]-mean_lag),-lim,lim);
            wheel_sync_trim[i]+=(target_sync-wheel_sync_trim[i])*alpha;
        } else {
            wheel_sync_trim[i]-=wheel_sync_trim[i]*alpha;
        }
        bool wheel_fresh=(bus.speed_mask&(1u<<i)) && (uint32_t)(now-bus.speed_ms[i])<=bus.c.fresh_ms;
        if (wheel_fresh && cmd_mag>=3.f) {
            float err_i=cmd_mag-copysignf(1.f,wheel_cmd_rpm[i])*bus.speed_rpm[i];
            float target_over=err_i<-3.f ? clamp(0.60f*(err_i+3.f),-over_lim,0.f) : 0.f;
            float over_alpha=target_over<wheel_over_trim[i] ? dt/(0.025f+dt) : dt/(0.04f+dt);
            wheel_over_trim[i]+=(target_over-wheel_over_trim[i])*over_alpha;
        } else {
            wheel_over_trim[i]-=wheel_over_trim[i]*alpha;
        }
        if (sync_ready || (wheel_fresh && wheel_over_trim[i]<-0.1f)) {
            float net_trim=clamp(wheel_sync_trim[i]+wheel_over_trim[i],-over_lim,lim);
            rpm[i]=copysignf(fmaxf(0.f,cmd_mag+net_trim),wheel_cmd_rpm[i]);
        }
    }
    /* Algorithm C: 0.4 RPM command hysteresis deadband paired with skip_unchanged_velocity.
       Bypass during braking, RW_APPROACH, and fine alignment for crisp stopping. */
    bool skip_deadband=fine_mode || approach_mode || braking || (mission==BASE_JOG && jog_end_coast);
    bool hold_sent=!skip_deadband && wheel_sent_valid;
    if (hold_sent) {
        for (unsigned i=0;i<4;++i) {
            if (fabsf(rpm[i])<2.f || rpm[i]*wheel_sent_rpm[i]<=0.f ||
                fabsf(rpm[i]-wheel_sent_rpm[i])>=0.4f) {
                hold_sent=false; break;
            }
        }
    }
    if (hold_sent) {
        for (unsigned i=0;i<4;++i) rpm[i]=wheel_sent_rpm[i];
    } else {
        for (unsigned i=0;i<4;++i) wheel_sent_rpm[i]=rpm[i];
        wheel_sent_valid=true;
    }
}
static bool debounce_laser_hit(bool active,uint32_t now,uint32_t *stamp,uint8_t *hits) {
    if (!active) { *hits=0u; return false; }
    if (*hits==0u) { *hits=1u; *stamp=now; return false; }
    if ((uint32_t)(now-*stamp)>=40u) { *hits=2u; *stamp=now; }
    return *hits>=2u;
}
static bool jog_laser_guard(const NavRange ranges[4],uint32_t now,float ca,float sa,bool check_flanks,
                            float dt,float *push_forward,float *speed_cap,const char **abort_why) {
    *push_forward=0.f;
    *speed_cap=1e6f;
    *abort_why=NULL;
    if (!patrol.direction) return true;
    const NavRange *side=&ranges[patrol.direction>0 ? NAV_LEFT : NAV_RIGHT];
    if (side->kind==NAV_HIT && side->mm>0.f && (uint32_t)(now-side->stamp_ms)<=bus.nav.range_age_ms) {
        if (side->mm<100.f) { *abort_why="SIDE OBSTACLE"; return false; }
        if (side->mm<260.f)
            *speed_cap=fminf(*speed_cap,braking_speed(side->mm-100.f,220.f,400.f,.25f));
    }
    if (!check_flanks) {
        laser_guard.front_hits=laser_guard.rear_hits=laser_guard.pinch_hits=0u;
        laser_guard.push_cmd=0.f;
        return true;
    }
    float half_w=.5f*bus.nav.body_width*fabsf(sa), half_l=.5f*bus.nav.body_length;
    bool front_fresh=ranges[NAV_FRONT].kind==NAV_HIT && ranges[NAV_FRONT].mm>0.f &&
                     (uint32_t)(now-ranges[NAV_FRONT].stamp_ms)<=bus.nav.range_age_ms;
    bool rear_fresh=ranges[NAV_REAR].kind==NAV_HIT && ranges[NAV_REAR].mm>0.f &&
                    (uint32_t)(now-ranges[NAV_REAR].stamp_ms)<=bus.nav.range_age_ms;
    float front_gap=front_fresh ? (ranges[NAV_FRONT].mm+bus.nav.sensor_offset[NAV_FRONT]-half_l)*ca-half_w : NAN;
    float rear_gap=rear_fresh ? (ranges[NAV_REAR].mm+bus.nav.sensor_offset[NAV_REAR]-(half_l+patrol.rear_extension_mm))*ca-half_w-patrol.rear_reserve_mm : NAN;
    bool pinched=front_fresh && front_gap<=2.f && rear_fresh && rear_gap<=2.f;
    if (debounce_laser_hit(pinched,now,&laser_guard.pinch_ms,&laser_guard.pinch_hits)) {
        *abort_why="RIDGE CLEARANCE";
        return false;
    }
    bool front_close=front_fresh && front_gap<24.f && (!rear_fresh || rear_gap>front_gap+10.f);
    bool rear_close=!front_close && rear_fresh && rear_gap<24.f && (!front_fresh || front_gap>rear_gap+10.f);
    bool front_deb=debounce_laser_hit(front_close,now,&laser_guard.front_ms,&laser_guard.front_hits);
    bool rear_deb=debounce_laser_hit(rear_close,now,&laser_guard.rear_ms,&laser_guard.rear_hits);
    float push_target=0.f;
    if (front_deb) {
        push_target=-clamp(2.2f*(24.f-front_gap),0.f,52.f);
        if (front_gap<12.f) *speed_cap=fminf(*speed_cap,fmaxf(65.f,65.f+8.f*fmaxf(0.f,front_gap)));
    } else if (rear_deb) {
        push_target=clamp(2.2f*(24.f-rear_gap),0.f,52.f);
        if (rear_gap<12.f) *speed_cap=fminf(*speed_cap,fmaxf(65.f,65.f+8.f*fmaxf(0.f,rear_gap)));
    }
    if (dt>0.f) {
        float slew=400.f*dt;
        laser_guard.push_cmd+=clamp(push_target-laser_guard.push_cmd,-slew,slew);
        if (push_target==0.f && fabsf(laser_guard.push_cmd)<0.5f) laser_guard.push_cmd=0.f;
    } else {
        laser_guard.push_cmd=push_target;
    }
    *push_forward=laser_guard.push_cmd;
    return true;
}
static void hold_row220_for_ridges(const NavInput *in,float yaw,float rate) {
    uint32_t now=in->now_ms;
    send_zero(now);
    patrol.command=0.f;
    patrol.jog_start_s=0.f;
    patrol.jog_peak_vel=0.f;
    patrol.scout_speed_ceiling=ROW_SCOUT_MM_S;
    reason="ROW220 WAIT RIDGES";
    if (!patrol.ridge_wait_since) patrol.ridge_wait_since=now;

    float remaining=patrol.route_mm-patrol.s;
    bool near_end=patrol.phase==RW_SCOUT && !patrol.target_id &&
                  remaining<=4.f && remaining>=-12.f && fabsf(yaw)<=2.5f;
    if (!near_end) zero_started=false;
    patrol.resting=near_end && stopped_on_encoders(in,rate);
    if (patrol.resting) {
        if (!patrol.station_since) patrol.station_since=now;
        if (now-patrol.station_since>=ROW220_END_HOLD_MS) {
            finish("ROW220 END",true);
            return;
        }
    } else {
        patrol.station_since=0;
    }
    if (now-patrol.ridge_wait_since>=ROW220_RIDGE_WAIT_MS)
        finish("ROW220 RIDGE COVERAGE",false);
}
static void tick_row_fine(const NavInput *in,float yaw,float rate,float dt,float ca,float sa) {
    uint32_t now=in->now_ms;
    float direction=patrol.stop_mm>patrol.fine_origin ? 1.f : -1.f;
    float remaining=direction*(patrol.stop_mm-patrol.s-patrol.velocity*in->odom_age_ms*.001f);
    if (upper_pick_busy() || !upper_pick_stowed()) {
        finish("ROW220 FINE GUARD",false);
        return;
    }
    /* Do not abort the mission on soft fine-align guards; settle smoothly to station. */
    if (now-patrol.fine_since>2800u || !pick_eth_net_peer() ||
        fabsf(yaw)>2.5f || direction*(patrol.s-patrol.fine_origin)<-5.f || remaining< -10.f ||
        !row220_ridges_clear(now,yaw,ca,in->x_mm) || now-patrol.pair_ms>bus.nav.range_age_ms) {
        send_zero(now);
        patrol.fine_since=0;
        patrol.command=0.f; patrol.resting=true;
        patrol.phase=RW_STATION; patrol.station_since=now; reason="ROW220 RECHECK";
        return;
    }
    float closing_v=fmaxf(0.f,direction*patrol.velocity);
    float brake_margin=1.8f+clamp(closing_v*.025f,0.f,2.0f);
    if (remaining<=brake_margin || patrol.fine_braking) {
        patrol.fine_braking=true;
        send_zero(now);
        if (stopped_on_encoders(in,rate)) {
            patrol.fine_since=0;
            patrol.command=0.f; patrol.resting=true;
            patrol.phase=RW_STATION; patrol.station_since=now; reason="ROW220 RECHECK";
            x5_report_ms=now-50u;
        }
        return;
    }
    float speed_limit=fminf(55.f,sqrtf(360.f*fmaxf(0.f,remaining-1.5f)));
    patrol.fine_speed=fminf(speed_limit,patrol.fine_speed+220.f*dt);
    float left=patrol.direction*direction*patrol.fine_speed;
    float turn=course_heading_turn(yaw,rate,dt,true,false);
    float rpm[4];
    row_forward_command=0.f; row_left_command=left;
    nav_mix(&bus.nav,sa*left,ca*left/bus.lateral_scale,turn,rpm);
    apply_lateral_wheel_guard(rpm,patrol.direction,dt,now);
    base_command_raw(&bus,rpm,now);
}

static void tick_row220(uint32_t now,float dt) {
    if (bus.fault || upper_pick_fault()) { finish(bus.fault?"ROW220 CAN":"ROW220 ARM FAULT",false); return; }
    if (patrol.phase==RW_WAIT) {
        if (!patrol.run_id) {
            patrol.run_id=platform_row_nonce();
            if (patrol.run_id) row_wire_begin(&row_wire,patrol.run_id);
        }
        if (!patrol.run_id) { reason="ROW220 WAIT RUN ID"; return; }
        if (!patrol.vision_ready) {
            reason=pick_eth_net_peer() ? "ROW220 WAIT X5 READY" : "ROW220 WAIT X5 LINK";
            return;
        }
        if (row_right_trigger && (key_raw || key_held)) { reason="ROW220 WAIT KEY RELEASE"; return; }
        if (!row_wheels_still(now)) { reason="ROW220 WAIT WHEEL FEEDBACK"; return; }
        if (!patrol.stow_requested) {
            if (!upper_pick_check_stowed(now)) { finish("ROW220 ID3 CHECK",false); return; }
            patrol.stow_requested=true; reason="ROW220 CHECK ID3"; return;
        }
        if (upper_pick_busy()) return;
        if (!upper_pick_stowed()) { finish("ROW220 RETRACT ID3 BEFORE START",false); return; }
        if (!wit_imu_yaw_fresh(&imu,now,200u) || !base_start(&bus,0.f)) {
            finish("ROW220 BASE START",false); return;
        }
        yaw0=imu.sample.yaw_deg; bus.od.x_mm=bus.od.y_mm=0.f;
        bus.lateral_scale=selected_scale(patrol.direction);
        if (patrol.open_field) {
            memset(&heading,0,sizeof heading);
            arc_row_begin(&arc.row,0.f,0.f);
            arc.row.slip=shuttle_slip_prior(patrol.direction>0)/bus.lateral_scale;
        }
        row_patrol_resume(&patrol,now); reason="ROW220 SCOUT";
    }
    float yaw=0,rate=0;
    NavInput in={0}; in.now_ms=now;
    in.yaw_ok=drive_heading(now,dt,&yaw,&rate);
    if (in.yaw_ok) base_nav_feedback(&bus,&in,yaw);
    if (patrol.open_field) {
        in.odom_ok=in.odom_ok && row_wheels.ready && now-row_wheels.oldest_ms<=bus.c.fresh_ms;
        in.vx_mm_s=row_wheels.forward_mm_s; in.vy_mm_s=row_wheels.left_mm_s;
    }
    patrol.pose_valid=in.yaw_ok && in.odom_ok && wit_imu_yaw_fresh(&imu,now,200u);
    if (!patrol.pose_valid) {
        send_zero(now); patrol.command=0.f; patrol.resting=zero_started=false;
        if (patrol.fine_since) {
            patrol.fine_since=0; patrol.phase=RW_STATION; patrol.station_since=now;
            reason="ROW220 RECHECK"; return;
        }
        patrol.ridge_wait_since=patrol.station_since=0;
        reason=!in.yaw_ok || !wit_imu_yaw_fresh(&imu,now,200u) ?
                        "ROW220 WAIT HEADING" : "ROW220 WAIT ODOM";
        return;
    }
    float ca=cosf(yaw*.01745329252f),sa=sinf(yaw*.01745329252f);
    patrol.s=patrol.direction*in.y_mm;
    patrol.velocity=patrol.direction*(sa*in.vx_mm_s+ca*in.vy_mm_s);
    row_forward_feedback=ca*in.vx_mm_s-sa*in.vy_mm_s;
    yaw_error=-yaw;
    if (patrol.fine_since) {
        tick_row_fine(&in,yaw,rate,dt,ca,sa);
        return;
    }
    if (patrol.phase==RW_PICKING && patrol.rolling_pick && !upper_pick_busy()) {
        if (!upper_pick_stowed()) { finish("ROW220 ID3 NOT RETRACTED",false); return; }
        row_wire_finish(&row_wire,&row_io,patrol.target_id,upper_pick_empty()?RW_EMPTY:RW_SUCCESS);
        row_patrol_resume(&patrol,now); zero_started=false; reason="ROW220 SCOUT";
    }
    if (patrol.phase==RW_STATION || (patrol.phase==RW_PICKING && !patrol.rolling_pick)) {
        send_zero(now);
        patrol.resting=stopped_on_encoders(&in,rate);
        if (fabsf(yaw)>25.f || (patrol.phase==RW_PICKING && fabsf(patrol.s-patrol.stop_mm)>60.f)) {
            finish("ROW220 STATION MOVED",false); return;
        }
        if (patrol.phase==RW_STATION && fabsf(patrol.s-patrol.stop_mm)>60.f) {
            row_wire_finish(&row_wire,&row_io,patrol.target_id,RW_SKIPPED);
            row_patrol_resume(&patrol,now); zero_started=false; reason="ROW220 SCOUT";
            return;
        }
        if (patrol.phase==RW_STATION && patrol.resting) {
            RowSnapshot station=row_snapshot(now);
            row_wire_station_pick(&row_wire,&row_io,&station);
        }
        if (patrol.phase==RW_STATION && now-patrol.station_since>8000u) {
            row_wire_finish(&row_wire,&row_io,patrol.target_id,RW_SKIPPED);
            row_patrol_resume(&patrol,now); zero_started=false; reason="ROW220 SCOUT";
        } else if (patrol.phase==RW_PICKING && !upper_pick_busy()) {
            if (!upper_pick_stowed()) { finish("ROW220 ID3 NOT RETRACTED",false); return; }
            row_wire_finish(&row_wire,&row_io,patrol.target_id,upper_pick_empty()?RW_EMPTY:RW_SUCCESS);
            row_patrol_resume(&patrol,now); zero_started=false; reason="ROW220 SCOUT";
        }
        return;
    }
    NavRange row_rays[4];
    rows_laser_snapshot(row_rays);
    if (!patrol.open_field) {
        bool moving=patrol.phase==RW_SCOUT || patrol.phase==RW_APPROACH;
        patrol.center_hold=patrol.phase==RW_SCOUT;
        bool clear=moving ? row_ridge_recenter(&patrol,&bus.nav,row_rays,now,yaw,rate,dt) :
                            row_ridge_body_clear(&patrol,&bus.nav,row_rays,now,yaw);
        bool tracked=row_patrol_track_ridges(&patrol,&bus.nav,row_rays,now,ca,in.x_mm);
        if (!clear || (!tracked && !(moving && heading_ridge_coverage(now)))) {
            if (moving && (patrol.have_line || patrol.s>=4.f)) {
                /* Never halt mid-run on dual-laser dropout: hold IMU heading & latched drift slip. */
                handle_untracked_ridge_move(row_rays,now,dt);
            } else {
                patrol.recenter_angle=patrol.recenter_target=0.f; patrol.recenter_dir=patrol.gap_votes=0; patrol.gap_count=0; patrol.recenter_fraction=1.f;
                hold_row220_for_ridges(&in,yaw,rate);
                return;
            }
        }
    }
    float row_laser_push=0.f, row_laser_cap=1e6f;
    const char *row_laser_abort=NULL;
    if (!jog_laser_guard(row_rays,now,ca,sa,!patrol.open_field,dt,&row_laser_push,&row_laser_cap,&row_laser_abort)) {
        finish(row_laser_abort,false); return;
    }
    patrol.ridge_wait_since=0;
    bool rolling_active=patrol.phase==RW_PICKING && patrol.rolling_pick;
    bool rolling_slow=rolling_active && !upper_pick_clear_to_cruise();
    float goal_s=rolling_slow ? (float)patrol.stop_mm : (rolling_active ? (float)patrol.route_mm : (float)patrol.stop_mm);
    patrol.yaw_recover=false;
    float along,forward=0.f;
    bool parking;
    if (patrol.open_field) {
        /* The slip prior is encoder forward travel minus ground travel per
           millimetre along the pass. The desired ground-normal coordinate is zero. */
        float age=in.odom_age_ms*.001f;
        float s_now=patrol.s+patrol.velocity*age;
        float x_now=in.x_mm+row_forward_feedback*age;
        patrol.line_x=arc.row.slip*patrol.s;
        float remaining=goal_s-s_now;
        float cruise_limit=rolling_slow ? 80.f : ((row_observing(now) || patrol.approach_observed) ? ROW_SCOUT_MM_S : row_tune.cruise);
        if (patrol.jog_speed_limit_mm_s>0.f) cruise_limit=fminf(cruise_limit,patrol.jog_speed_limit_mm_s);
        arc_row_open_tick(&arc.row,cruise_limit,remaining,arc.row.slip*s_now-x_now,yaw,patrol.velocity,row_forward_feedback,dt,&along,&forward);
        speed=arc.row.speed; patrol.command=along;
        parking=goal_s-patrol.s<=4.f && fabsf(along)<1.f && !rolling_active;
    } else {
        float remaining=goal_s-patrol.s;
        float predicted=remaining-patrol.velocity*(in.odom_age_ms*.001f);
        bool clear=patrol.phase==RW_SCOUT && patrol.confirmed_clear && now-patrol.clear_ms<=900u;
        float limit=rolling_slow ? 80.f :
                    (patrol.phase==RW_APPROACH || row_observing(now) ? ROW_SCOUT_MM_S :
                     clear ? ROW_PATROL_CLEAR_MM_S : ROW_RIDGE_CRUISE_MM_S);
        bool right=patrol.direction<0;
        limit=fminf(limit,right ? 220.f : 250.f);
        if (patrol.jog_speed_limit_mm_s>0.f) limit=fminf(limit,patrol.jog_speed_limit_mm_s);
        limit*=patrol.recenter_fraction;
        if (patrol.phase==RW_SCOUT) {
            limit=fminf(limit,fmaxf((float)ROW_SCOUT_MM_S,patrol.ridge_limit));
            limit=row_ridge_scout_ceiling(&patrol,limit,dt);
        }
        if ((patrol.phase==RW_SCOUT || patrol.phase==RW_APPROACH) && !patrol.yaw_recover) {
            const float rise_s=right ? 1.00f : 0.90f;
            patrol.jog_start_s=fminf(rise_s,patrol.jog_start_s+dt);
            float u=patrol.jog_start_s/rise_s;
            float ramp=0.15f+0.85f*(u*u*(3.f-2.f*u));
            limit*=ramp;
            float v=fmaxf(0.f,patrol.velocity);
            if (v>patrol.jog_peak_vel) patrol.jog_peak_vel=v;
            else patrol.jog_peak_vel=fmaxf(v,patrol.jog_peak_vel-180.f*dt);
            /* In the right launch test, the order reached 182 mm/s while the
               wheel estimate was 13 mm/s. Limit that lead until traction builds. */
            float launch_release=clamp((patrol.s-120.f)/120.f,0.f,1.f);
            limit=fminf(limit,patrol.jog_peak_vel+(right ? 90.f : 110.f)+250.f*launch_release);
        }
        patrol.fast_profile=false;
        if (patrol.yaw_recover) {
            along=patrol.command=0.f;
        } else {
            along=(patrol.phase==RW_APPROACH && !rolling_active)
                  ? row_approach_speed(&patrol,predicted,yaw,limit,dt)
                  : row_heading_speed(&patrol,predicted,yaw,limit,dt);
        }
        speed=along;
        if (patrol.phase==RW_SCOUT || patrol.phase==RW_APPROACH) {
            row_patrol_observe_drift(&patrol,&bus.nav,row_rays,now,ca,in.x_mm);
            float slip_cap=fminf(68.f,0.38f*along);
            float slip_ff=clamp(patrol.drift_slip*along,-slip_cap,slip_cap);
            float target_fwd=clamp(slip_ff+recenter_forward_command(&patrol,along,yaw),-75.f,75.f);
            forward=clamp(target_fwd,row_forward_command-200.f*dt,row_forward_command+200.f*dt);
        }
        float stop_lead=patrol.phase==RW_APPROACH ? 2.5f+clamp(fmaxf(0.f,patrol.velocity)*.025f,0.f,3.0f) : 0.f;
        parking=!patrol.yaw_recover && !rolling_active &&
                ((remaining<=4.f && along<1.f) || (patrol.phase==RW_APPROACH && predicted<=stop_lead));
    }
    bool at_route_end=patrol.phase==RW_SCOUT && goal_s-patrol.s<=4.f;
    bool centered=fabsf(yaw)<=(at_route_end ? 2.5f : 1.8f) &&
                  (at_route_end || !patrol.open_field || fabsf(patrol.line_x-in.x_mm)<=8.f);
    if (parking && centered) {
        send_zero(now);
        if (!jog_zero_since) jog_zero_since=now ? now : 1u;
        patrol.resting=stopped_on_encoders(&in,rate);
        if (!patrol.resting) {
            if (patrol.phase==RW_SCOUT && !bus.sync_zero && bus.batch_submitted &&
                now-jog_zero_since>=120u && fabsf(patrol.s-patrol.route_mm)<=12.f) {
                unsigned still=0, dragging=0;
                for (unsigned w=0;w<NAV_WHEEL_COUNT;++w) {
                    float sp=fabsf(bus.speed_rpm[w]);
                    if (sp<=5.f) ++still;
                    else if (sp>=10.f) ++dragging;
                }
                if (still>=3u && dragging==1u) finish("ROW220 END",true);
            }
            return;
        }
        if (patrol.phase==RW_APPROACH) {
            if (fabsf(patrol.s-patrol.stop_mm)>30.f) {
                row_wire_finish(&row_wire,&row_io,patrol.target_id,RW_SKIPPED);
                row_patrol_resume(&patrol,now); zero_started=false; return;
            }
            patrol.phase=RW_STATION; patrol.station_since=now; reason="ROW220 RECHECK";
            x5_report_ms=now-50u;
            RowSnapshot station=row_snapshot(now);
            row_wire_station_pick(&row_wire,&row_io,&station);
        } else {
            if (fabsf(patrol.s-patrol.route_mm)>80.f) {
                finish("ROW220 END POSITION",false); return;
            }
            /* Hold the end station briefly for final camera frames. A nearby
             * unattempted fruit can still reserve this same parking position. */
            if (!patrol.station_since) patrol.station_since=now;
            if (now-patrol.station_since>=ROW220_END_HOLD_MS) finish("ROW220 END",true);
        }
        return;
    }
    patrol.resting=zero_started=false; patrol.station_since=0; jog_zero_since=0;
    if (row_laser_cap<1e5f) {
        along=fminf(along,row_laser_cap);
        speed=patrol.command=along;
    }
    if (row_laser_push>0.f) forward=fmaxf(forward,row_laser_push);
    else if (row_laser_push<0.f) forward=fminf(forward,row_laser_push);
    forward=clamp(forward,-75.f,75.f);
    float left=patrol.direction*along;
    float v_trim=cruise_velocity_trim(along,goal_s-patrol.s,yaw,
                 !patrol.open_field && patrol.phase==RW_SCOUT && !rolling_active && row_laser_cap>1e5f,dt);
    float left_drive=patrol.direction*(along+v_trim);
    float turn=course_heading_turn(yaw,rate,dt,true,patrol.open_field);
    turn=cap_lateral_turn(turn,along,yaw);
    row_forward_command=forward; row_left_command=left;
    float rpm[4];
    mix_lateral_command(forward,left_drive,yaw,turn,rpm);
    apply_lateral_wheel_guard(rpm,patrol.direction,dt,now);
    base_command_raw(&bus,rpm,now);
    reason=patrol.yaw_recover ? "ROW220 YAW RECOVER" :
           rolling_active ? (rolling_slow ? "ROW220 ROLL PICK" : "ROW220 ROLL CLEAR")
                          : (patrol.phase==RW_APPROACH ? "ROW220 APPROACH" : "ROW220 SCOUT");
}
/* Wheel speed replies are instantaneous and staggered. Compare the signed
   encoder travel of each wheel over several CAN cycles against its own
   submitted orders, including reversed wheels during heading correction. */
static void observe_start_orders(bool reset) {
    for (unsigned w=0;w<4;++w) {
        BaseOrderSample *old=&jog_tracking.previous[w], *s=&bus.snapshot_order[w];
        uint32_t dt=s->ms-old->ms, p=s->area[0]-old->area[0], n=s->area[1]-old->area[1];
        if (!reset && dt && dt<=bus.c.fresh_ms) {
            float scale=1.f/bus.c.wire_per_rpm;
            jog_tracking.net_order[w]+=((float)p-(float)n)*scale;
            /* A position reply only resolves net travel. If the order changed
               sign between these two particular encoder exposures, neither
               half can be attributed reliably. Use the other real intervals. */
            float expected=((float)p+(float)n)*scale;
            if ((!p || !n) && expected>=4.f*dt) {
                float actual=(float)(bus.last_position[w]-jog_tracking.last_encoder[w])*(60000.f/base_pos_per_rev(&bus));
                if (n) actual=-actual;
                jog_tracking.demand[w]+=expected;
                jog_tracking.matched[w]+=fminf(actual,expected);
                jog_tracking.support_ms[w]+=dt;
            }
        }
        *old=*s;jog_tracking.last_encoder[w]=bus.last_position[w];
    }
}
static void reset_start_window(void) {
    memset(jog_tracking.demand,0,sizeof jog_tracking.demand);
    memset(jog_tracking.matched,0,sizeof jog_tracking.matched);
    memset(jog_tracking.net_order,0,sizeof jog_tracking.net_order);
    memset(jog_tracking.support_ms,0,sizeof jog_tracking.support_ms);
    jog_tracking.start_x=bus.od.x_mm;
}
static bool jog_wheel_overspeed(float actual_rpm,float ordered_rpm) {
    return actual_rpm>1.6f*ordered_rpm+8.f;
}
static bool start_window_follows(uint32_t stamp,uint32_t window) {
    JogTractionWindow sample={0};
    sample.ms=stamp;sample.dt_ms=(uint16_t)window;
    float ds=patrol.s-jog_tracking.start_s, dx=bus.od.x_mm-jog_tracking.start_x;
    sample.side10=telemetry_value(10.f*ds);sample.forward10=telemetry_value(10.f*dx);
    sample.body_ok=ds>=.03f*window && fabsf(dx)<=fmaxf(1.2f,.65f*ds);
    float scale=10.f/window;
    for (unsigned w=0;w<4;++w) {
        float demand=jog_tracking.demand[w], matched=jog_tracking.matched[w];
        float measured=(float)(bus.last_position[w]-jog_tracking.start_position[w])*(60000.f/base_pos_per_rev(&bus));
        bool spinning=patrol.jog_manual_launch && jog_wheel_overspeed(fabsf(measured)/window,demand/window);
        if (jog_tracking.support_ms[w]>=60u && matched>=.55f*demand && !spinning)
            sample.pass_mask|=(uint8_t)(1u<<w);
        sample.order10[w]=telemetry_value(scale*jog_tracking.net_order[w]);
        sample.measured10[w]=telemetry_value(scale*measured);
        sample.demand10[w]=telemetry_value(scale*demand);
        sample.matched10[w]=telemetry_value(scale*matched);
        sample.support_ms[w]=(uint16_t)jog_tracking.support_ms[w];
    }
    if (jog_traction_log.count<16u) {
        jog_traction_log.windows[jog_traction_log.count]=sample;
        ++jog_traction_log.count;
    }
    return sample.pass_mask==15u && sample.body_ok;
}
static bool lateral_jog_wheels_follow(void) {
    uint32_t stamp=bus.od_ms;
    uint32_t delta=stamp-jog_tracking.sample_ms;
    if (!delta) return jog_tracking.following;
    bool reset=!jog_tracking.sample_ms || delta>bus.c.fresh_ms;
    jog_tracking.sample_ms=stamp;
    if (patrol.jog_cold_start) observe_start_orders(reset);
    if (!reset) {
        for (unsigned w=0;w<4;++w)
            jog_tracking.rpm_ms[w]+=(float)(bus.applied[w]*bus.c.sign[w])/bus.c.wire_per_rpm*(float)delta;
        uint32_t window=stamp-jog_tracking.start_ms;
        if (window<120u) return jog_tracking.following;
        bool was_following=jog_tracking.following;
        bool progressing=(patrol.have_line || patrol.s>=20.f) &&
                         patrol.s-jog_tracking.start_s>=.03f*window;
        bool severe=!progressing;
        jog_tracking.following=progressing;
        int leaders[4]={0};
        bool unstarted=false;
        for (unsigned w=0;w<4;++w) {
            float ordered=jog_tracking.rpm_ms[w]/(float)window;
            float measured=(float)(bus.last_position[w]-jog_tracking.start_position[w])*
                           (60000.f/base_pos_per_rev(&bus))/(float)window;
            if (fabsf(ordered)>=8.f) {
                float matched=measured*copysignf(1.f,ordered);
                bool spinning=patrol.jog_manual_launch && jog_wheel_overspeed(matched,fabsf(ordered));
                if (matched<.55f*fabsf(ordered) || spinning) jog_tracking.following=false;
                if (matched<=2.f || matched<.30f*fabsf(ordered) || spinning) severe=true;
                if (fabsf(measured)<=2.f || (patrol.jog_manual_launch && matched<.55f*fabsf(ordered)))
                    unstarted=true;
                if (matched>=8.f && matched>=.65f*fabsf(ordered)) leaders[w]=ordered<0.f?-1:1;
            }
        }
        for (unsigned w=0;w<4;++w) jog_tracking.lead_sign[w]=unstarted?leaders[w]:0;
        if (patrol.jog_cold_start) {
            jog_tracking.following=start_window_follows(stamp,window);
            if (patrol.jog_manual_launch) {
                jog_tracking.launch_good_windows=jog_tracking.following ? jog_tracking.launch_good_windows+1u : 0u;
                jog_tracking.following=jog_tracking.launch_good_windows>=2u;
            }
        }
        /* A single moderate lag window can result from acceleration or load
           transfer. Only an established adaptive leg may hold its last order
           for this window; the next miss or any severe loss uses the usual cap. */
        jog_tracking.follow_hold=!patrol.jog_cold_start &&
                                 was_following && !jog_tracking.following && !severe;
    } else {
        jog_tracking.following=jog_tracking.follow_hold=false;
        jog_tracking.launch_good_windows=0;
        memset(jog_tracking.lead_sign,0,sizeof jog_tracking.lead_sign);
    }
    jog_tracking.start_ms=stamp;
    jog_tracking.start_s=patrol.s;
    if (patrol.jog_cold_start) reset_start_window();
    memset(jog_tracking.rpm_ms,0,sizeof jog_tracking.rpm_ms);
    memcpy(jog_tracking.start_position,bus.last_position,sizeof jog_tracking.start_position);
    return jog_tracking.following;
}
static void balance_rolling_start(float rpm[4],float left,float yaw,float dt,bool manual_launch) {
    /* Only trim the translational part, preserving normal and yaw orders.
       An unstarted wheel retains its command. Corrections are bounded in
       magnitude and slew, with neither a wheel-specific gain nor windup. */
    float trim_limit=manual_launch ? .18f : .15f;
    bool launch=(manual_launch ? fabsf(yaw)<3.5f : patrol.s<100.f && fabsf(yaw)<.75f) &&
                fabsf(left)>=20.f && fabsf(left)<=180.f;
    float lateral[4];nav_mix(&bus.nav,0.f,left/bus.lateral_scale,0.f,lateral);
    for(unsigned w=0;w<4;++w) {
        bool ahead=launch && jog_tracking.lead_sign[w]*lateral[w]>0.f &&
                   lateral[w]*rpm[w]>0.f;
        float target=ahead?trim_limit:0.f;
        float step=manual_launch ? 2.0f*dt : dt;
        jog_tracking.lead_trim[w]+=clamp(target-jog_tracking.lead_trim[w],-step,step);
        if (launch && lateral[w]*rpm[w]>0.f) {
            float cut=fminf(jog_tracking.lead_trim[w]*fabsf(lateral[w]),trim_limit*fabsf(rpm[w]));
            rpm[w]-=copysignf(cut,rpm[w]);
        }
    }
}
/* Fine positioning is part of the same finite leg (and its elapsed time).
   It never orders travel along the row and can never start the next leg. */
static void tick_training_alignment(uint32_t now,float dt,const NavInput *in,float yaw,float rate) {
    float measured=wit_imu_wrap_deg(imu.sample.yaw_deg-training.yaw_deg);
    if (!jog_heading_fresh(now)) {finish("ALIGN IMU",false);return;}
    if (fabsf(measured)>=2.f) {finish(patrol.jog_adaptive?"ALIGN YAW LIMIT":"YAW LIMIT",false);return;}
    if (now-training.align_ms>3500u || fabsf(in->x_mm-training.align_x)>36.f ||
        fabsf(patrol.s-training.align_s)>6.f) {finish("ALIGN RANGE",false);return;}
    NavRange rays[4]; rows_laser_snapshot(rays);
    float gaps[2];
    unsigned obs=train_observation(rays,now,measured,jog_rear_overhang_mm,gaps);
    float f=gaps[0],b=gaps[1];
    if (f<bus.nav.margin+15.f || b<bus.nav.margin+25.f) {finish("ALIGN CLEARANCE",false);return;}
    if (obs==PAIR_LOST || obs==PAIR_WIDTH) {finish(obs==PAIR_LOST?"ALIGN LASER LOST":"ALIGN WIDTH",false);return;}
    /* Run 36364: fresh hits aged 104/2 ms missed the pairing window by
       2 ms. Hold zero until BOTH sensors have supplied a newer exposure. */
    if (training.pair_wait_ms && now-training.pair_wait_ms>=250u) {finish("ALIGN PAIR TIMEOUT",false);return;}
    if (obs==PAIR_SKEW || (training.pair_wait_ms &&
        ((int32_t)(rays[0].stamp_ms-training.wait_stamp[0])<=0 ||
         (int32_t)(rays[1].stamp_ms-training.wait_stamp[1])<=0))) {
        if (!training.pair_wait_ms) {
            training.pair_wait_ms=now;
            training.wait_stamp[0]=rays[0].stamp_ms; training.wait_stamp[1]=rays[1].stamp_ms;
        }
        reason="ALIGN WAIT PAIR";send_zero(now);zero_started=false;
        training.settle_forward=training.settle_turn=0.f;return;
    }
    training.pair_wait_ms=0;
    if (!alignment_room(measured,f,b)) {finish("ALIGN OFFSET",false);return;}
    reason=training.align==ALIGN_START ? "ALIGN START" : "ALIGN END";
    float diff=f-b-training.reference_diff;
    if (fabsf(diff)<=10.f && fabsf(measured)<=.65f) {
        send_zero(now); training.settle_forward=training.settle_turn=0.f;
        if (stopped_on_encoders(in,rate)) {
            bool end=training.align==ALIGN_END;
            training.align=ALIGN_NONE;
            zero_started=false;
            if (end) {
                bool arrived=fabsf(patrol.s-patrol.stop_mm)<=6.f;
                finish(arrived?"END":"OVERSHOOT",arrived);
            }
        }
        return;
    }
    zero_started=false;
    float vf=fabsf(diff)>8.f ? clamp(.9f*diff,-20.f,20.f) : 0.f;
    float turn=fabsf(measured)>.5f ? clamp(-2.4f*measured-.25f*rate,-2.5f,2.5f) : 0.f;
    float ca=cosf(yaw*.01745329252f),sa=sinf(yaw*.01745329252f);
    training.settle_forward+=clamp(vf-training.settle_forward,-120.f*dt,120.f*dt);
    training.settle_turn+=clamp(turn-training.settle_turn,-15.f*dt,15.f*dt);
    row_forward_command=training.settle_forward; row_left_command=0.f; row_turn=training.settle_turn;
    speed=0.f;
    float rpm[4];
    nav_mix(&bus.nav,ca*row_forward_command,-sa*row_forward_command/bus.lateral_scale,row_turn,rpm);
    base_command_raw(&bus,rpm,now);
}
/* The mux samples the faces at different instants. The newest faster face
   may have just passed the slower exposure by 102 ms (run 90868), while
   its previous real exposure was only 5 ms away from the slower one. */
static void remember_jog_ranges(const NavRange raw[4]) {
    for(unsigned i=0;i<2u;++i) {
        if (jog_faces.latest[i].kind!=NAV_HIT ||
            (int32_t)(raw[i].stamp_ms-jog_faces.latest[i].stamp_ms)>0) {
            jog_faces.previous[i]=jog_faces.latest[i];
            jog_faces.latest[i]=raw[i];
        }
    }
}
static bool jog_previous_pair(uint32_t now,float yaw,NavRange pair[4]) {
    unsigned newer=(int32_t)(pair[1].stamp_ms-pair[0].stamp_ms)>0 ? 1u:0u;
    NavRange latest=pair[newer];
    pair[newer]=jog_faces.previous[newer];
    unsigned age=now-pair[0].stamp_ms, other=now-pair[1].stamp_ms;
    if (other>age) age=other;
    float v=fmaxf(fabsf(patrol.velocity),fabsf(patrol.command)),gaps[2];
    /* Exposure age plus the loaded response and braking travel must fit
       within the tracker's existing paired span. */
    if (train_observation(pair,now,yaw,jog_rear_overhang_mm,gaps)==PAIR_GOOD &&
        v*(.22f+.001f*age)+v*v/(2.f*530.f)<=360.f &&
        row_ridge_body_clear(&patrol,&bus.nav,pair,now,yaw)) return true;
    pair[newer]=latest;
    return false;
}
static bool jog_range_pair(uint32_t now,float yaw,const NavRange raw[4],NavRange pair[4]) {
    memcpy(pair,raw,4*sizeof *pair);
    float gaps[2];
    unsigned obs=train_observation(raw,now,yaw,jog_rear_overhang_mm,gaps);
    if (obs==PAIR_WIDTH || obs==PAIR_LOST) { finish("RIDGE COVERAGE",false);return false; }
    remember_jog_ranges(raw);
    bool waiting=jog_faces.wait_ms!=0u;
    if (obs==PAIR_GOOD && (!waiting ||
        ((int32_t)(raw[0].stamp_ms-jog_faces.wait_stamp[0])>0 &&
         (int32_t)(raw[1].stamp_ms-jog_faces.wait_stamp[1])>0))) {
        jog_faces.wait_ms=0;
        return true;
    }
    float v=fmaxf(fabsf(patrol.velocity),fabsf(patrol.command));
    if (!waiting && obs==PAIR_SKEW && jog_previous_pair(now,yaw,pair)) return true;
    if(v>60.f || (waiting && now-jog_faces.wait_ms>=250u)) {
        finish("RIDGE COVERAGE",false);return false;
    }
    if(!waiting) {
        jog_faces.wait_ms=now;
        jog_faces.wait_stamp[0]=raw[0].stamp_ms;jog_faces.wait_stamp[1]=raw[1].stamp_ms;
    }
    send_zero(now);
    zero_started=false;
    patrol.command=row_turn=row_left_command=row_forward_command=0.f;
    patrol.jog_cruise_rise_s=0.f;
    patrol.face_sample_valid=patrol.slip_origin_valid=patrol.optical_rate_valid=false;
    reason="RIDGE WAIT PAIR";
    return false;
}
static float rolling_normal_target(RowPatrol *r,RowNormalCorrection normal,float along,float dt) {
    /* Run 3132495876: at 24 mm/s, a 19 mm/s ordinary correction left two
       wheels near zero. Blend out the startup budget only after all four
       shafts qualify; direct clearance avoidance keeps its full authority. */
    r->jog_center_release=r->jog_cold_start ? 0.f : fminf(1.f,r->jog_center_release+dt/.32f);
    float t=r->jog_center_release, blend=t*t*(3.f-2.f*t);
    float predicted=fminf(along,fmaxf(0.f,r->velocity)+25.f*blend);
    float bias=r->slip_ratio*predicted*r->forward_bias_scale;
    float full=bias+clamp(2.8f*normal.center_mm,-55.f,55.f);
    float limited=clamp(full,-.2f*along,.2f*along);
    /* Preserve main translation during ordinary centering on all long lateral
       jogs. Close-face avoidance below may exceed this budget. */
    full=clamp(full,-.30f*along,.30f*along);
    float target=limited+blend*(full-limited);
    float away=bias+clamp(2.8f*normal.avoid_mm,-85.f,85.f);
    if (normal.avoid_mm>0.f) target=fmaxf(target,away);
    if (normal.avoid_mm<0.f) target=fminf(target,away);
    return clamp(target,-270.f,270.f);
}
static bool jog_progress_expired(uint32_t now,float remaining) {
    (void)now; (void)remaining;
    jog_tracking.progress_started=false;
    return false;
}
enum { JOG_RECOVERY_ATTEMPTS=2, JOG_UNLOAD_MS=280, JOG_UNLOAD_LIMIT_MS=1800, JOG_PROBE_LIMIT_MS=1100 };
static void jog_recovery_state(JogRecoveryPhase phase,const char *status,uint32_t now) {
    jog_recovery.phase=phase;
    jog_recovery.since=now;
    reason=status;
    report_ms=now;
    report(now);
}

static void jog_begin_recovery(uint32_t now) {
    if (jog_recovery.phase==JOG_RECOVERY_IDLE &&
        (jog_recovery.attempts==0 || patrol.s>=jog_recovery.recovery_s+120.f)) {
        jog_recovery.attempts=0;
        jog_recovery.recovery_s=patrol.s;
    }
    jog_load.stalled_id=0;
    memset(jog_load.stall,0,sizeof jog_load.stall);
    jog_tracking.progress_started=false;
    jog_tracking.launch_limit=0.f;
    patrol.command=patrol.jog_peak_vel=patrol.jog_start_s=patrol.jog_cruise_rise_s=0.f;
    trim=0.f;
    zero_started=false;
    send_zero(now);
    if (jog_recovery.attempts<JOG_RECOVERY_ATTEMPTS)
        jog_recovery_state(JOG_RECOVERY_UNLOAD,"RECOVERY UNLOAD",now);
    else jog_recovery_state(JOG_RECOVERY_HOLD,"RECOVERY HOLD",now);
}

static bool jog_recovery_clear(const NavRange rays[4],uint32_t now,float yaw,float rate) {
    if (fabsf(yaw)>8.f) return false;
    const NavRange *side=&rays[patrol.direction>0 ? NAV_LEFT : NAV_RIGHT];
    bool side_valid=(side->kind==NAV_HIT || side->kind==NAV_CLEAR) && side->mm>0.f &&
                    now-side->stamp_ms<=bus.nav.range_age_ms;
    if (side_valid && side->mm<120.f) return false;
    if (!patrol.have_line) return row_open_selected && side_valid;
    float projected=fabsf(yaw)+2.f+fminf(2.f,.12f*fabsf(rate));
    float gaps[2];
    return train_observation(rays,now,projected,jog_rear_overhang_mm,gaps)==PAIR_GOOD &&
           gaps[NAV_FRONT]>bus.nav.margin && gaps[NAV_REAR]>bus.nav.margin+patrol.rear_reserve_mm;
}

static bool jog_wheels_track(uint32_t now,float min_order,float min_speed) {
    if (bus.speed_mask!=15u) return false;
    for (unsigned w=0;w<NAV_WHEEL_COUNT;++w) {
        float order=(float)(bus.applied[w]*bus.c.sign[w])/bus.c.wire_per_rpm;
        float actual=copysignf(1.f,order)*bus.speed_rpm[w];
        if (now-bus.speed_ms[w]>bus.c.fresh_ms || fabsf(order)<min_order ||
            actual<min_speed || (patrol.jog_manual_launch && jog_wheel_overspeed(actual,fabsf(order)))) return false;
    }
    return true;
}

static float jog_launch_envelope(uint32_t elapsed_ms) {
    float u=fminf(1.f,(float)elapsed_ms/ROW_MANUAL_JOG_LAUNCH_MS);
    return ROW_MANUAL_JOG_LAUNCH_MM_S*u*u*(3.f-2.f*u);
}

/* A suspected stall keeps the jog and odometry live. A confirmed drive fault
   still takes the independent CAN stop path before this controller executes. */
static bool tick_jog_recovery(const NavInput *in,float yaw,float rate,float remaining,float dt) {
    uint32_t now=in->now_ms;
    uint32_t elapsed=now-jog_recovery.since;
    yaw_error=-yaw; heading.rate=rate;
    if (jog_recovery.phase==JOG_RECOVERY_HOLD) {
        send_zero(now);
        if (elapsed>=5000u) finish("RECOVERY HOLD",false);
        return true;
    }

    NavRange rays[4];
    rows_laser_snapshot(rays);
    bool clear=jog_recovery_clear(rays,now,yaw,rate);
    if (jog_recovery.phase==JOG_RECOVERY_UNLOAD) {
        send_zero(now);
        if (elapsed>=JOG_UNLOAD_MS && stopped_on_encoders(in,rate)) {
            if (remaining<=6.f && !patrol.jog_cold_start) {
                bool arrived=fabsf(remaining)<=6.f;
                finish(arrived?"END":"OVERSHOOT",arrived);
                return true;
            }
            if (clear && remaining>20.f) {
                ++jog_recovery.attempts;
                jog_recovery.probe_s=patrol.s;
                jog_recovery_state(JOG_RECOVERY_PROBE,"RECOVERY PROBE",now);
                return true;
            }
        }
        if (elapsed>=JOG_UNLOAD_LIMIT_MS) jog_recovery_state(JOG_RECOVERY_HOLD,"RECOVERY HOLD",now);
        return true;
    }

    if (jog_load.stalled_id || !clear || elapsed>=JOG_PROBE_LIMIT_MS) {
        jog_begin_recovery(now);
        return true;
    }
    if (patrol.s>=jog_recovery.probe_s+12.f && jog_wheels_track(now,8.f,6.f)) {
        patrol.jog_cold_start=patrol.jog_follow_hold=false;
        bus.track_start_orders=false;
        patrol.jog_start_s=.35f;
        if (patrol.jog_rolling_profile) patrol.jog_start_s=patrol.jog_manual_launch ? .45f : .65f;
        patrol.jog_peak_vel=fmaxf(0.f,patrol.velocity);
        jog_tracking.launch_limit=patrol.command;
        jog_recovery_state(JOG_RECOVERY_IDLE,"RECOVERY RESUMED",now);
        return false;
    }

    /* Bounded same-direction crawl with a separate, gentle acceleration ramp. */
    float cap=braking_speed(remaining,95.f,350.f,.25f);
    float accel=jog_recovery.attempts==1 ? 220.f : 160.f;
    float along=fminf(cap,accel*.001f*elapsed);
    float left=patrol.direction*along;
    float forward=0.f;
    if (patrol.have_line) {
        (void)row_ridge_recenter(&patrol,&bus.nav,rays,now,yaw,rate,dt);
        forward=clamp(recenter_forward_command(&patrol,along,yaw),-.20f*along,.20f*along);
    }
    float turn=cap_jog_turn(clamp(-2.f*yaw-.20f*rate,-10.f,10.f),forward,left,yaw,.45f);
    speed=patrol.command=along;
    row_forward_command=forward; row_left_command=left; row_turn=turn;
    float rpm[4];
    mix_lateral_command(forward,left,yaw,turn,rpm);
    apply_lateral_wheel_guard(rpm,patrol.direction,dt,now);
    base_command_raw(&bus,rpm,now);
    return true;
}
static void tick_jog(uint32_t now,float dt) {
    if (bus.fault) { report_base_fault(); finish("CAN",false); return; }
    float yaw=0,rate=0;
    NavInput in={0}; in.now_ms=now;
    in.yaw_ok=drive_heading(now,dt,&yaw,&rate) && wit_imu_yaw_fresh(&imu,now,200u);
    if (!in.yaw_ok) { finish("IMU",false); return; }
    base_nav_feedback(&bus,&in,yaw);
    if (!in.odom_ok) {
        if (patrol.pose_valid || now-patrol.since>bus.c.fresh_ms*3u) finish("ODOM",false);
        else send_zero(now);
        return;
    }
    patrol.pose_valid=true; patrol.s=patrol.direction ? patrol.direction*in.y_mm : in.x_mm;
    if (patrol.s < -6.f) { finish("DIRECTION",false); return; }
    /* A finite jog expires even if a spinning/slipping wheel never advances
       the along-route encoder estimate enough to reach the requested point. */
    if (jog_recovery.phase!=JOG_RECOVERY_HOLD &&
        (uint64_t)(now-patrol.since)>2000u+40ull*(unsigned)patrol.stop_mm) { finish("TIMEOUT",false); return; }
    float ca=cosf(yaw*.01745329252f),sa=sinf(yaw*.01745329252f);
    float remaining=patrol.stop_mm-patrol.s;
    row_forward_feedback=ca*in.vx_mm_s-sa*in.vy_mm_s;
    patrol.velocity=patrol.direction*(sa*in.vx_mm_s+ca*in.vy_mm_s);
    if (jog_recovery.phase==JOG_RECOVERY_IDLE && (jog_load.stalled_id || jog_progress_expired(now,remaining)))
        jog_begin_recovery(now);
    if (jog_recovery.phase!=JOG_RECOVERY_IDLE && tick_jog_recovery(&in,yaw,rate,remaining,dt)) return;
    if (training.leg && training.align!=ALIGN_NONE) {
        tick_training_alignment(now,dt,&in,yaw,rate);return;
    }
    bool long_lateral=patrol.jog_rolling_profile;
    bool heading_jog=patrol.direction && patrol.have_line && !training.leg &&
                     patrol.lean_target_mm==0.f && patrol.lean_offset_mm==0.f;
    float heading_factor=1.f,measured=0.f,projected_yaw=0.f;
    bool adaptive_yaw=patrol.jog_adaptive && !patrol.jog_cold_start;
    patrol.jog_yaw_crawl=false;
    patrol.jog_heading_room=false;
    if (long_lateral && patrol.have_line && !heading_jog) {
        if (!jog_heading_fresh(now)) { finish("IMU",false); return; }
        measured=fabsf(wit_imu_wrap_deg(imu.sample.yaw_deg-yaw0));
        if (trace_leg.active) training_peak_yaw=fmaxf(training_peak_yaw,measured);
        float yaw_abort=adaptive_yaw ? 3.f : (training.leg ? 2.f : 2.8f);
        if (measured>=yaw_abort) { finish("YAW LIMIT",false); return; }
        if (adaptive_yaw) {
            if (measured<1.65f) patrol.jog_yaw_recovery_ms=0;
            if (measured>=2.f) {
                if (!patrol.jog_yaw_recovery_ms) patrol.jog_yaw_recovery_ms=now;
                else if (now-patrol.jog_yaw_recovery_ms>=750u) {
                    finish("YAW RECOVERY",false); return;
                }
            }
        }
        /* A rate transient can reduce speed; only a measured yaw breach
           latches the stop. Include sample age already projected into yaw. */
        projected_yaw=fabsf(yaw+clamp(.10f*rate,-.70f,.70f));
        float fraction=clamp((2.3f-fmaxf(measured,projected_yaw))/1.4f,0.f,1.f);
        heading_factor=fraction*fraction*(3.f-2.f*fraction);
    }
    float line_error=-in.x_mm,edge=0.f,clearance_factor=1.f;
    RowNormalCorrection normal={0};
    NavRange ranges[4]; rows_laser_snapshot(ranges);
    if (patrol.direction && !patrol.have_line && !row_open_selected) {
        (void)row_patrol_track_ridges(&patrol,&bus.nav,ranges,now,ca,in.x_mm);
        heading_jog=patrol.direction && patrol.have_line && !training.leg &&
                    patrol.lean_target_mm==0.f && patrol.lean_offset_mm==0.f;
    }
    float laser_push=0.f, laser_speed_cap=1e6f;
    const char *laser_abort=NULL;
    if (patrol.direction && !jog_laser_guard(ranges,now,ca,sa,!row_open_selected && !training.leg,
                                             dt,&laser_push,&laser_speed_cap,&laser_abort)) {
        finish(laser_abort,false); return;
    }
    if (patrol.have_line) {
        if (long_lateral && !heading_jog && !row_ridge_body_clear(&patrol,&bus.nav,ranges,now,yaw)) {
            finish("RIDGE CLEARANCE",false); return;
        }
        NavRange pair[4];
        bool strict_pair=long_lateral && !heading_jog;
        if (strict_pair && !jog_range_pair(now,yaw,ranges,pair)) return;
        if (heading_jog) {
            float gaps[2];
            remember_jog_ranges(ranges);
            if (train_observation(ranges,now,yaw,jog_rear_overhang_mm,gaps)==PAIR_SKEW)
                jog_previous_pair(now,yaw,ranges);
            (void)row_ridge_recenter(&patrol,&bus.nav,ranges,now,yaw,rate,dt);
        }
        bool tracked=row_patrol_track_ridges(&patrol,&bus.nav,strict_pair?pair:ranges,now,ca,in.x_mm);
        /* A launch that already covered 20 mm can stall in the yaw slowdown
           well before 100 mm. Allow the bounded crawl only with a clear pair. */
        if (heading_jog && tracked && patrol.ridge_limit>ROW_SCOUT_MM_S &&
            patrol.s>=20.f && remaining>160.f && fabsf(yaw)>2.5f && fabsf(yaw)<=7.f) {
            float projected=fabsf(yaw)+2.f+fminf(2.f,.12f*fabsf(rate));
            patrol.jog_heading_room=row_ridge_body_clear(&patrol,&bus.nav,ranges,now,projected);
        }
        if (heading_jog && !tracked && heading_ridge_coverage(now)) {
            tracked=true; patrol.ridge_limit=ROW_SCOUT_MM_S;
        }
        if (strict_pair && (!tracked || patrol.ridge_limit<=ROW_SCOUT_MM_S)) {
            /* The distance pass requires both faces to bound the swept rear.
               A new launch is needed after coverage returns. */
            patrol.optical_rate_valid=false; patrol.forward_bias_scale=0.f;
            finish("RIDGE COVERAGE",false); return;
        }
        if (!tracked) {
            if (heading_jog) {
                /* Keep rolling under locked IMU heading & latched drift slip if both lasers drop out. */
                handle_untracked_ridge_move(ranges,now,dt);
                tracked=true;
            } else {
                patrol.recenter_angle=patrol.recenter_target=0.f; patrol.recenter_dir=patrol.gap_votes=0; patrol.gap_count=0; patrol.recenter_fraction=1.f;
                send_zero(now); trim=patrol.command=patrol.jog_start_s=patrol.jog_cruise_rise_s=patrol.jog_peak_vel=0.f;
                reason="WAIT RIDGES"; return;
            }
        }
        guarded_lean_update(strict_pair?pair:ranges,now,dt);
        line_error=patrol.line_x+patrol.lean_offset_mm-in.x_mm;
        if (strict_pair) {
            clearance_factor=row_ridge_clearance(&patrol,&bus.nav,ranges,now,line_error,yaw,rate,
                                                  row_forward_feedback,row_tune.normal_accel,&normal);
            /* At the start of run 97263, a rate spike predicted a 2-degree
               swing while the actual yaw and both flank clearances stayed
               close to their references. Only after traction is established,
               permit a crawl during that rate-only, low-speed transient. */
            bool startup_rate_pulse=adaptive_yaw && patrol.s<120.f && measured<=.6f &&
                projected_yaw>=1.65f && projected_yaw<3.f &&
                fabsf(patrol.velocity)<=110.f && patrol.command<=110.f;
            if (adaptive_yaw && (measured>=1.65f || startup_rate_pulse)) {
                /* Require a paired observation with enough clearance for the
                   entire 3-degree recovery envelope, including corner swing. */
                float gaps[2];
                bool recover_clear=train_observation(pair,now,3.f,jog_rear_overhang_mm,gaps)==PAIR_GOOD &&
                    gaps[NAV_FRONT]>=bus.nav.margin+15.f && gaps[NAV_REAR]>=bus.nav.margin+25.f;
                if (!recover_clear && measured>=2.f) { finish("RIDGE CLEARANCE",false); return; }
                if (recover_clear && projected_yaw<3.f) {
                    patrol.jog_yaw_crawl=true;
                    heading_factor=fmaxf(heading_factor,startup_rate_pulse?.30f:.10f);
                }
            }
        } else if (heading_jog) clearance_factor=patrol.recenter_fraction;
        else edge=fabsf(line_error)+.5f*bus.nav.body_width*fabsf(sa);
    }
    float along;
    float previous_command=patrol.command;
    float lead_rpm=55.f;
    float lead_mm_s=lead_rpm*(3.14159265f/60.f)*bus.nav.wheel_diameter*bus.lateral_scale;
    bool launch_active=patrol.jog_manual_launch && !jog_tracking.launch_released;
    bool following=(long_lateral || patrol.jog_manual_launch) && lateral_jog_wheels_follow();
    bool launch_confirmed=launch_active && following && jog_wheels_track(now,6.f,4.f);
    if (patrol.jog_cold_start && (long_lateral || launch_active)) {
        if (launch_active ? launch_confirmed : following) {
            patrol.jog_cold_start=false;
            bus.track_start_orders=false;
        } else if (!jog_tracking.launch_ms) jog_tracking.launch_ms=now;
        else if (!launch_active && now-jog_tracking.launch_ms>=1600u) {
            if (training.leg) { finish("START NO TRACTION",false); return; }
            patrol.jog_cold_start=false;
            bus.track_start_orders=false;
        }
    }
    if (launch_confirmed && patrol.s>=180.f) {
        jog_tracking.launch_released=true;
        launch_active=false;
    }
    if (long_lateral) {
        patrol.jog_follow_hold=jog_tracking.follow_hold && now-jog_tracking.start_ms<160u;
        float projected=remaining-fmaxf(0.f,patrol.velocity)*(in.odom_age_ms*.001f);
        along=row_lateral_2200_speed(&patrol,projected,yaw,fminf(clearance_factor,heading_factor),following,dt);
    } else if (heading_jog) {
        along=row_heading_jog_speed(&patrol,remaining,yaw,lead_mm_s,dt);
    } else along=row_jog_speed(&patrol,remaining,yaw,edge,dt);
    if ((!heading_jog || long_lateral) && patrol.direction && patrol.have_line && !training.leg && patrol.s<120.f) {
        /* At 5 mm of right travel the front-left drive reached 4998 mA at a
           25 RPM order. Limit the lateral component while traction builds. */
        along=fminf(along,fmaxf(0.f,patrol.velocity)+lead_mm_s);
        patrol.command=along;
    }
    if (launch_active) {
        /* Start all wheels on the same S-curve. Above breakaway speed, advance
           from measured traction and leave less lead over the chassis feedback. */
        uint32_t elapsed=now-jog_tracking.launch_ms;
        bool accelerating=launch_confirmed && elapsed>=ROW_MANUAL_JOG_LAUNCH_MS;
        float accel=accelerating ? 240.f : 260.f;
        float target=accelerating ? fmaxf((float)ROW_MANUAL_JOG_LAUNCH_MM_S,patrol.velocity+80.f) : jog_launch_envelope(elapsed);
        jog_tracking.launch_limit+=clamp(target-jog_tracking.launch_limit,-280.f*dt,accel*dt);
        float next_limit=previous_command+accel*dt;
        if (!accelerating) next_limit=fminf(next_limit,fmaxf(target,previous_command-280.f*dt));
        along=fminf(along,fminf(jog_tracking.launch_limit,next_limit));
        patrol.command=along;
    } else if (patrol.jog_manual_launch && !following && !jog_tracking.follow_hold) {
        /* Ease back toward breakaway speed if traction is lost after launch. */
        along=fminf(along,fmaxf((float)ROW_MANUAL_JOG_LAUNCH_MM_S,previous_command-280.f*dt));
        patrol.command=along;
    }
    if (laser_speed_cap<1e5f) {
        along=fminf(along,laser_speed_cap);
        patrol.command=along;
    }
    /* R31.20 coasted another 8 mm from its first zero at 106 mm/s. Send
       zero ahead of the endpoint and wait for fresh stationary feedback. */
    if ((long_lateral || patrol.direction!=0) && remaining<=2.f+clamp(patrol.velocity*.06f,0.f,12.f))
        jog_end_coast=true;
    if (jog_end_coast || remaining<=2.f || (remaining<=4.f && along<1.f)) {
        /* One spinning wheel can integrate a very short encoder target before
           the start deadline. A diagnostic jog must never count that as arrival. */
        if (patrol.jog_cold_start) {
            if (launch_active) {
                patrol.jog_cold_start=false;
                bus.track_start_orders=false;
            } else {
                finish("START NO TRACTION",false);
                return;
            }
        }
        send_zero(now);
        if (!jog_zero_since) jog_zero_since=now ? now : 1u;
        if (stopped_on_encoders(&in,rate)) {
            if (jog_end_coast && remaining>6.f) {
                jog_end_coast=zero_started=false;
                jog_zero_since=0;
                patrol.command=0.f;
                return;
            }
            bool arrived=fabsf(remaining)<=6.f;
            if (arrived && training.leg) {
                float gaps[2],measured=wit_imu_wrap_deg(imu.sample.yaw_deg-training.yaw_deg);
                NavRange rays[4];rows_laser_snapshot(rays);
                unsigned obs=train_observation(rays,now,measured,jog_rear_overhang_mm,gaps);
                if (obs==PAIR_LOST || obs==PAIR_WIDTH) {
                    finish("ALIGN RANGES",false);return;
                }
                if (obs==PAIR_SKEW || !departure_window(measured,gaps[0]-gaps[1])) {
                    training.align=ALIGN_END; training.align_ms=now;
                    training.align_x=in.x_mm;training.align_s=patrol.s;
                    training.settle_forward=training.settle_turn=0.f;zero_started=false;
                    tick_training_alignment(now,dt,&in,yaw,rate);return;
                }
            }
            finish(arrived?"END":"OVERSHOOT",arrived);
        }
        if (!training.leg && !bus.sync_zero && bus.batch_submitted &&
            now-jog_zero_since>=120u && fabsf(remaining)<=6.f) {
            unsigned still=0, dragging=0;
            for (unsigned w=0;w<NAV_WHEEL_COUNT;++w) {
                float sp=fabsf(bus.speed_rpm[w]);
                if (sp<=5.f) ++still;
                else if (sp>=10.f) ++dragging;
            }
            if (still>=3u && dragging==1u) {
                finish("END",true);
                return;
            }
        }
        return;
    }
    reason=launch_active ? (launch_confirmed ? "START RAMP" : "START FOLLOW") : "MOVE";
    yaw_error=-yaw;
    float open_cap=fminf(25.f,.35f*along);
    float forward=patrol.direction ? clamp(-1.6f*in.x_mm,-open_cap,open_cap) : along;
    float left=patrol.direction ? patrol.direction*along : clamp(-1.6f*in.y_mm,-25.f,25.f);
    float turn=clamp(-4.f*yaw-.36f*rate,-12.f,12.f);
    if (patrol.have_line) {
        if (heading_jog) {
            patrol.yaw_recover=false;
            if (!launch_active && patrol.velocity>=100.f && wheel_guard_scale>=0.98f && fabsf(yaw)<2.2f) {
                row_patrol_observe_drift(&patrol,&bus.nav,ranges,now,ca,in.x_mm);
            } else {
                patrol.drift_origin_valid=false;
            }
            if (!training.leg && !launch_active && patrol.velocity>=140.f &&
                patrol.drift_samples>=3u && patrol.direction) {
                unsigned idx=patrol.direction>0 ? 1u : 0u;
                jog_learned_drift[idx]=clamp(jog_learned_drift[idx]+clamp(patrol.drift_slip-jog_learned_drift[idx],-0.02f*dt,0.02f*dt),-0.14f,0.14f);
            }
            float slip_cap=fminf(68.f,0.38f*along);
            float slip_ff=clamp(patrol.drift_slip*along,-slip_cap,slip_cap);
            float target_fwd=clamp(slip_ff+recenter_forward_command(&patrol,along,yaw),-75.f,75.f);
            forward=clamp(target_fwd,row_forward_command-200.f*dt,row_forward_command+200.f*dt);
        } else if (long_lateral) {
            float target=rolling_normal_target(&patrol,normal,along,dt);
            float slew=row_tune.normal_accel*dt;
            forward=clamp(target,row_forward_command-slew,row_forward_command+slew);
            float jog_cap=along<15.f ? 40.f : fminf(60.f,0.40f*along);
            forward=clamp(forward,-jog_cap,jog_cap);
        } else {
            float normal_cap=along<15.f ? 40.f :
                             (fabsf(line_error)>25.f ? fminf(70.f,0.42f*along)
                                                     : fminf(55.f,0.32f*along));
            forward=jog_ridge_normal_command(line_error,along,patrol.direction,normal_cap,dt);
        }
        if (patrol.direction && along>=15.f) {
            float ratio_cap=(launch_active || along<180.f)
                              ? fminf(55.f,0.26f*along)
                              : fminf(65.f,0.30f*along);
            forward=clamp(forward,-ratio_cap,ratio_cap);
        }
        if (patrol.direction && fabsf(yaw)>2.0f)
            forward*=clamp((5.5f-fabsf(yaw))/3.5f,0.25f,1.0f);
        speed=along;
        turn=course_heading_turn(yaw,rate,dt,true,false);
        if (patrol.direction) turn=cap_lateral_turn(turn,along,yaw);
        if (heading_jog && fabsf(left)>=20.f)
            turn=cap_jog_turn(turn,forward,left,yaw,.68f);
    }
    if (launch_active) {
        float blend=clamp((jog_tracking.launch_limit-ROW_MANUAL_JOG_LAUNCH_MM_S)/60.f,0.f,1.f);
        float normal_cap=(.22f+.14f*blend)*along;
        float turn_cap=fabsf(yaw)>3.5f ? 22.f : (12.f+6.f*blend);
        forward=clamp(forward,-normal_cap,normal_cap);
        turn=clamp(turn,-turn_cap,turn_cap);
        if (fabsf(left)>=20.f)
            turn=cap_jog_turn(turn,forward,left,yaw,.50f+.18f*blend);
    }
    if (fabsf(yaw)>=4.5f && along<65.f) {
        forward=clamp(forward,-15.f,15.f);
        turn=clamp(-4.f*yaw-.36f*rate,-22.f,22.f);
        if (fabsf(rate)<3.f) turn=copysignf(fmaxf(fabsf(turn),16.f),-yaw);
    }
    float bounded_push=(along>=35.f) ? clamp(laser_push,-fminf(52.f,fmaxf(32.f,0.50f*along)),fminf(52.f,fmaxf(32.f,0.50f*along))) : laser_push;
    if (bounded_push>0.f) forward=fmaxf(forward,bounded_push);
    else if (bounded_push<0.f) forward=fminf(forward,bounded_push);
    forward=clamp(forward,-75.f,75.f);
    row_forward_command=forward; row_left_command=left;
    row_turn=turn; heading.rate=rate;
    float v_trim=cruise_velocity_trim(along,remaining,yaw,
                 heading_jog && !patrol.jog_cold_start && !launch_active && laser_speed_cap>1e5f,dt);
    float left_drive=patrol.direction ? patrol.direction*(along+v_trim) : left;
    float rpm[4]; mix_lateral_command(forward,left_drive,yaw,turn,rpm);
    apply_lateral_wheel_guard(rpm,patrol.direction,dt,now);
    if (launch_active || (long_lateral && patrol.have_line)) balance_rolling_start(rpm,ca*left,yaw,dt,launch_active);
    base_command_raw(&bus,rpm,now);
}
static void tick_run(uint32_t now,float dt) {
    if (mission==BASE_JOG) { tick_jog(now,dt); return; }
    if (mission==ROW220) { tick_row220(now,dt); return; }
    if (mission==SHUTTLE) trial.sent=0;
    if (mission==SHUTTLE && !trial.manual && now-trial.lease_ms>4500u) { finish("HOST LINK",false); return; }
    if (bus.fault) { finish("CAN",false); return; }
    if (mission==TEST_ENTRY && step==1 && now-test_start_ms>=30000u) { finish("ENTRY TEST TIMEOUT",false); return; }
    NavInput in={0};
    in.now_ms=now;
    float yaw,rate;
    in.yaw_ok=drive_heading(now,dt,&yaw,&rate);
    if (!in.yaw_ok) { row_feedback_wait(ROW_WAIT_GYRO); reason="WAIT GYRO"; send_zero(now); return; }
    yaw_error=-yaw;
    base_nav_feedback(&bus,&in,yaw);
    if (mission==SHUTTLE || right_wall_leg() || reverse_leg.active) {
        in.odom_ok=in.odom_ok && row_wheels.ready && now-row_wheels.oldest_ms<=bus.c.fresh_ms;
        in.vx_mm_s=row_wheels.forward_mm_s;
        in.vy_mm_s=row_wheels.left_mm_s;
    }
    if (!in.odom_ok) { row_feedback_wait(ROW_WAIT_WHEELS); reason="WAIT WHEELS"; send_zero(now); return; }
    float ca=cosf(yaw*.01745329252f), sa=sinf(yaw*.01745329252f);
    float df=in.x_mm-origin_f, dl=in.y_mm-origin_l;
    progress=front_dir*df+left_dir*dl;
    cross_error=-left_dir*df+front_dir*dl;
    float vf=ca*in.vx_mm_s-sa*in.vy_mm_s, vl=sa*in.vx_mm_s+ca*in.vy_mm_s;
    float along=front_dir*vf+left_dir*vl;
    float current=progress+along*(in.odom_age_ms*.001f);
    bool row_control=mission==SHUTTLE || right_wall_leg() || reverse_leg.active;
    float turn=course_heading_turn(yaw,rate,dt,row_control,mission==SHUTTLE);
    NavRange r[4];
    rows_laser_snapshot(r);
    if (mission==SHUTTLE) { shuttle_run(&in,r,vf,vl,turn,ca,sa,dt); return; }
    if (reverse_leg.active) { reverse_run(&in,r,current,along,-vl,rate,turn,ca,sa,dt); return; }
    if (mission==STRAIGHT_ONLY) { straight_run(&in,r,along,current,rate,turn,ca,sa,dt); return; }
    if (step==1 && (mission==ARC_FIRST || mission==FULL_COURSE)) {
        if (!arc.all_rays && current>2750.f) {
            rows_laser_set_mask(STRAIGHT_LASERS | (1u<<NAV_RIGHT)); arc.all_rays=true;
        }
        arc.measured_f=vf; arc.measured_r=-vl; arc.peak_f=fmaxf(arc.peak_f,vf);
        straight_run(&in,r,along,current,rate,turn,ca,sa,dt);
        if (step==1) {arc.forward=speed;arc.right=straight.right;}
        return;
    }
    if (right_wall_leg()) {
        if (r[NAV_RIGHT].kind==NAV_UNKNOWN && (rows_laser_weak_mask() & (1u<<NAV_RIGHT)))
            r[NAV_RIGHT].kind=NAV_NO_RETURN;
        int result=arc_route_tick(&arc,&in,r,vf,-vl,yaw,dt);
        observe_row_motion(&r[NAV_RIGHT],now,arc.right,-vl);
        RowRecord *h=&history[row_number%HISTORY_COUNT];
        h->row_ms=now-h->start_ms;
        h->right_mm=(int)lroundf(progress);
        h->last_ch7=arc.row.right_hits ? (int)arc.row.last_right : -1;
        h->max_gap=arc.row.max_fix_gap_ms;
        h->range_waits=arc.row.range_waits;
        h->cmd_lows=row_diag.command_lows;
        h->enc_lows=row_diag.encoder_lows;
        h->rear_hits=arc.row.rear_hits;
        h->rear_min=arc.row.rear_min;
        h->front_holds=arc.row.front_holds;
        h->rear_holds=arc.row.rear_holds;
        h->reversals=arc.row.reversals;
        h->flank_slows=arc.row.flank_slows;
        h->peak_normal=(unsigned)fmaxf(h->peak_normal,fabsf(in.x_mm-origin_f));
        h->peak_yaw_cdeg=(unsigned)fmaxf(h->peak_yaw_cdeg,100.f*fabsf(yaw));
        reason=arc.reason;
        if (result<0) { finish(reason,false); return; }
        if (result>0) {
            if (mission==FULL_COURSE) {
                send_zero(now);
                if (!stopped_on_encoders(&in,rate)) return;
            }
            h->row_end=mission==FULL_COURSE ? "RIGHT65" : arc.row.edge_exit ? "CH3_EDGE_TO_BACK" : "CH7_TO_BACK";
            h->last_ch7=hit(&r[NAV_RIGHT],now) ? (int)r[NAV_RIGHT].mm : -1;
            recording_row=false;
            record_step(&r[NAV_RIGHT],now); ++completed;
            if (mission==FULL_COURSE) {
                rows_laser_set_mask(ALL_LASERS);
                begin_step(step+1,&in);
            } else {
                reverse_leg.row_mm=(int)lroundf(progress);
                if (hit(&r[NAV_RIGHT],now)) {
                    reverse_leg.min_right=(unsigned)r[NAV_RIGHT].mm;
                }
                reverse_leg.turn_ms=now;
                reverse_leg.active=true;
                arc.phase=3;
                begin_step(step+1,&in);
                /* Count 700 mm from the turn, compensating for the age of
                   the last encoder position. Carry both field components. */
                origin_f+=vf*(in.odom_age_ms*.001f);
                speed=-arc.forward;
                straight.accel=-arc.row.trim_accel;
                reverse_leg.left_cmd=-arc.right;
                reverse_leg.left_accel=-arc.row.right_accel;
                reverse_run(&in,r,0.f,-vf,-vl,rate,turn,ca,sa,dt);
            }
            return;
        }
        zero_started=false;
        float rpm[4];
        speed=hypotf(arc.forward,arc.right);
        nav_mix(&bus.nav,ca*arc.forward-sa*arc.right,-ca*arc.right-sa*arc.forward,turn,rpm);
        base_command_raw(&bus,rpm,now); return;
    }
    if (flank_blocked(r,now,yaw)) { reason="CHECK SIDE CLEARANCE"; send_zero(now); return; }
    Kind kind=path[step].kind;
    float remaining=target-current;
    float goal;
    reason="TRAVEL";
    if (kind==ENTRY) {
        goal=entry_speed(&in,&r[NAV_FRONT],along,current,ca);
        if (along>entry_peak_mm_s) entry_peak_mm_s=(int)along;
        if (entry.docking) {
            dock_entry(&in,r,along,rate,turn,ca,sa,dt);
            return;
        }
    } else {
        goal=brake_limit(remaining,kind==ROW ? 360.f : 190.f);
    }
    if (!settled && fabsf(yaw)<10.f) {
        if (kind==ROW) {
            if (observe_wall(&in,&r[face],along)) settled=true;
        } else if (kind!=ENTRY) {
            if (hit(&r[face],now) && r[face].mm<48.f) { finish("OBSTACLE",false); return; }
            if (path[step].kind==SHIFT) observe_opening(&in,r,along);
            settled=(path[step].kind==PARK || opening.found_edge) && current>=target-2.f;
        }
    }
    if (state!=RUN) return;
    if (wall.hold) { reason="VERIFY RANGE / OBSTACLE"; send_zero(now); return; }
    if (kind==ROW && wall.slow) { goal=fminf(goal,80.f); reason="END APPROACH"; }
    /* At the nominal endpoint a little more travel is allowed only towards
       a recently tracked end wall that still reports real free clearance. */
    if (kind==ROW && remaining<30.f) {
        bool observed=wall.closing && current-wall.closing_p<120.f && hit(&r[face],now)
                       && fabsf(at_ray(&in,&r[face],along)+r[face].mm-wall.intercept)<65.f
                       && r[face].mm>200.f-bus.nav.sensor_offset[face]+12.f;
        if (observed && remaining>-.14f*length) goal=fmaxf(goal,38.f);
        else if (remaining<=2.f) { goal=0; reason="WAIT END WALL"; }
    } else if ((kind==SHIFT || kind==PARK) && remaining<30.f && remaining>2.f) goal=fmaxf(goal,10.f);
    if (path[step].kind==SHIFT && !opening.found_edge && remaining<=2.f) {
        goal=0; reason="WAIT RIDGE EDGE";
    }
    if (fabsf(yaw)>=10.f) { goal=0; reason="ALIGN"; }
    if (settled) { goal=0; reason="SETTLING"; }
    speed+=clamp(goal-speed,-800.f*dt,700.f*dt);
    if (settled && speed<=.5f) {
        if (fabsf(yaw)>2.f || fabsf(cross_error)>10.f) {
            zero_started=false;
            reason="CENTER AT CORNER";
            drive_field(0,clamp(-2.f*cross_error,-38.f,38.f),turn,ca,sa,now);
            return;
        }
        send_zero(now);
        if (in.peak_wheel_mm_s>2.f || fabsf(rate)>2.f) { zero_started=false; return; }
        if (!zero_started) { zero_started=true; zero_ms=now; return; }
        if (now-zero_ms<100) return;
        for (unsigned w=0; w<NAV_WHEEL_COUNT; ++w)
            if ((int32_t)(bus.speed_ms[w]-zero_ms)<=0) return;
        record_step(&r[face],now);
        if (path[step].kind==ROW) ++completed;
        if (step+1==N_POINTS) { finish("AT BAY",true); return; }
        begin_step(step+1,&in);
        report(now);
        return;
    }
    float cross_v=(settled || goal<=0) ? 0 : clamp(-2.f*cross_error,-55,55);
    drive_field(speed,cross_v,turn,ca,sa,now);
}
void app_init(void) {
    training_cancel();
    memset(selected_yaw_bias,0,sizeof selected_yaw_bias);
    memset(training.bias,0,sizeof training.bias);
    /* One-time migration for this chassis from the interrupted R24 batch:
       LEG 1 reached the right wall, 17.91 deg original heading, five pairs.
       A committed checkpoint always supersedes this historical start. */
    manual.done=1; manual.pairs=5; manual.ref=1791;
    uint32_t checkpoint;
    if (platform_progress_load(&checkpoint)) {
        unsigned done=(checkpoint>>21)&63u, pairs=(checkpoint>>16)&31u;
        int ref=(int16_t)checkpoint;
        if (pairs && pairs<=20u && done<=2u*pairs && abs(ref)<=18000) {
            manual.done=done; manual.pairs=pairs; manual.ref=ref; manual.saved=true;
        }
    }
    lateral_milli[0]=lateral_milli[1]=1000;
    if (platform_lateral_scale_load(&checkpoint)) {
        unsigned right=checkpoint&4095u,left=(checkpoint>>12)&4095u;
        if (right>=250 && right<=2000 && left>=250 && left<=2000) {
            lateral_milli[0]=(uint16_t)right; lateral_milli[1]=(uint16_t)left;
        }
    }
    jog_rear_overhang_mm=10; jog_rear_overhang_set=false;
    jog_slip_milli[0]=200; jog_slip_milli[1]=0;
    jog_learned_drift[0]=0.f; jog_learned_drift[1]=0.f;
    if (platform_jog_learning_load(&checkpoint)) {
        unsigned right=checkpoint&1023u,left=(checkpoint>>10)&1023u;
        if (!(checkpoint&0x07f00000u) && right<=600u && left<=600u) {
            jog_slip_milli[0]=(int)right-300; jog_slip_milli[1]=(int)left-300;
        }
    }
    memcpy(jog_saved_slip_milli,jog_slip_milli,sizeof jog_slip_milli);
    BaseConfig c=base_default_config();
    NavConfig chassis=nav_default_config();
    c.x_firmware=true; c.wire_per_rpm=10; c.wire_limit=7000;
    c.x_accel=BASE_X_ACCEL_CRUISE; c.emm_accel=BASE_EMM_ACCEL_CRUISE;
    c.period_ms=BASE_CAN_PERIOD_MS; c.skip_unchanged_velocity=true;
    chassis.max_rpm=c.wire_limit/c.wire_per_rpm;
    base_init(&bus,&c,&chassis);
    fw_sync_start(0,true,true);
    wit_imu_init(&imu);
    have_yaw_rate=false;
    upper_ready=upper_pick_init();
    platform_watch_gyro_rx();
    rows_laser_init();
    mission=ARC_FIRST;
    rows_laser_set_mask(ALL_LASERS);
    state=READY; reason="IDLE"; key_raw=key_held=0xff;
    key_armed=false; inspect_pending=false; inspect_axis=0; row_right_trigger=false; row_open_selected=false;
    memset(&power_read,0,sizeof power_read);
    memset(&wheel_cfg,0,sizeof wheel_cfg);
    memset(&pending_row_detail,0,sizeof pending_row_detail);
    first_feedback_pending=false;
    straight.min_left=-1;
    arc.exit_front=-1;
    platform_uart_write("READY | KEY0/1/2/3: right-camera ID1/3/5 row 2200mm body-right mode=RIDGES | press again: stop | center: RESET | rev=" ROUTE_REV "\r\n");
}
void app_imu_byte(uint8_t byte,uint32_t now) {
    bool had_yaw=imu.sample.yaw_valid;
    if (wit_imu_feed(&imu,byte,now)==WIT_IMU_YAW_UPDATED) {
        uint32_t dt=now-rate_reference_ms;
        if (trace_leg.active)
            training_peak_yaw=fmaxf(training_peak_yaw,fabsf(wit_imu_wrap_deg(imu.sample.yaw_deg-trace_leg.reference)));
        if (!had_yaw || dt>=10u) {
            have_yaw_rate=had_yaw && dt<=200u;
            if (have_yaw_rate) sampled_yaw_rate=1000.f*wit_imu_wrap_deg(imu.sample.yaw_deg-rate_reference_yaw)/dt;
            rate_reference_yaw=imu.sample.yaw_deg; rate_reference_ms=now;
        }
    }
}
void app_can_rx(const mc_frame_t *f,uint32_t now) {
    if (fw_sync_receive(f)) return;
    if (cfg_receive(f)) return;
    if (power_read.id && power_idle() && power_receive(f)) return;
    if (jog_load_receive(f,now)) return;
    uint32_t previous_rr=bus.speed_ms[NAV_RR];
    if (!base_rx(&bus,f,true,false,now) || bus.mode!=BASE_CYCLE ||
        bus.speed_ms[NAV_RR]==previous_rr) return;
    /* The bus polls the four speeds in order. Capture at the accepted RR
       reply, before the first speed from the next batch can overwrite FL. */
    const float *rpm=bus.speed_rpm;
    float factor=bus.nav.wheel_diameter*3.14159265f/(4.f*60.f);
    row_wheels.forward_mm_s=(rpm[NAV_FL]+rpm[NAV_FR]+rpm[NAV_RL]+rpm[NAV_RR])*factor;
    row_wheels.left_mm_s=(-rpm[NAV_FL]+rpm[NAV_FR]+rpm[NAV_RL]-rpm[NAV_RR])*factor*bus.lateral_scale;
    row_wheels.oldest_ms=bus.speed_ms[NAV_FL];
    row_wheels.ready=true;
}
static void print_row_record(const RowRecord *h) {
    char msg[480];
    snprintf(msg,sizeof msg,"ROWHIST n=%u row=%s entry_ms=%lu in_f=%d in_r=%d row_ms=%lu right_mm=%d ch7=%d cmd_low=%u enc_low=%u range_wait=%u gap_ms=%u max_cross_mm=%u max_yaw_cdeg=%u front_holds=%u rear_holds=%u flank_slows=%u trim_rev=%u rear_frames=%u rear_min_mm=%d back=%s back_mm=%d back_min_ch7=%d back_peak_mm_s=%d\r\n",
        h->number,h->row_end?h->row_end:"RUN",(unsigned long)h->entry_ms,h->entry_forward,h->entry_right,
        (unsigned long)h->row_ms,h->right_mm,h->last_ch7,h->cmd_lows,h->enc_lows,
        h->range_waits,h->max_gap,h->peak_normal,h->peak_yaw_cdeg,h->front_holds,h->rear_holds,h->flank_slows,h->reversals,
        h->rear_hits,h->rear_hits?(int)h->rear_min:-1,h->back_end?h->back_end:"--",
        h->back_mm,h->back_min_right,h->back_peak);
    platform_uart_write(msg);
    GapReport left=h->entry_gap,right=h->back_gap;
    snprintf(msg,sizeof msg,"WALL75 n=%u left_in_band=%u left_frames=%u left_min=%d left_max=%d right_in_band=%u right_frames=%u right_min=%d right_max=%d back_at_min_mm=%d\r\n",
        h->number,left.in_band,left.frames,left.frames?(int)left.min_mm:-1,left.frames?(int)left.max_mm:-1,
        right.in_band,right.frames,right.frames?(int)right.min_mm:-1,right.frames?(int)right.max_mm:-1,h->back_at_min_mm);
    platform_uart_write(msg);
}
static const struct { const char *key; int *value; int low,high; } settings[]={
    {"rearover",&jog_rear_overhang_mm,0,200},
    {"speed",&row_tune.cruise,220,680},{"acc",&row_tune.accel,280,860},
    {"dec",&row_tune.decel,450,950},{"jerk",&row_tune.jerk,1200,5000},
    {"linep",&row_tune.line_gain,300,1500},{"lined",&row_tune.line_damping,100,650},
    {"dead",&row_tune.deadband,4,18},{"yawp",&row_tune.yaw_p,2000,5500},
    {"yawd",&row_tune.yaw_d,180,800},{"velp",&row_tune.speed_p,0,450},
    {"veli",&row_tune.speed_i,0,400},{"nacc",&row_tune.normal_accel,90,300},
    {"njerk",&row_tune.normal_jerk,550,2400},{"fronti",&row_tune.front_i,0,1000},
    {"flank",&row_tune.flank_band,20,48},{"leftff",&row_tune.left_ff,0,140},
    {"ref",&trial_reference_cdeg,-18000,18000}
};
static void configure(char *arg) {
    char *value=strchr(arg,' '),*end;
    if (value) *value++=0;
    if (value && training.active) { platform_uart_write("CFG REFUSED training active\r\n"); return; }
    for (unsigned i=0;i<sizeof settings/sizeof *settings;++i) {
        if (strcmp(arg,settings[i].key)) continue;
        if (value) {
            long v=strtol(value,&end,10);
            if (end==value || *end || v<settings[i].low || v>settings[i].high) break;
            if (settings[i].value==&jog_rear_overhang_mm) {
                if (state==RUN || state==STOPPING) {
                    platform_uart_write("CFG REFUSED rear geometry in use\r\n"); return;
                }
                jog_rear_overhang_set=true;
            }
            *settings[i].value=(int)v;
        }
        char reply[48];
        snprintf(reply,sizeof reply,"CFG %s=%d\r\n",arg,*settings[i].value);
        platform_uart_write(reply); return;
    }
    platform_uart_write("CFG ERROR\r\n");
}
static const char *configure_imu_230400(void) {
    const unsigned verified=GYRO_HAVE_ANGLE|GYRO_HAVE_BAUD;
    imu.used=0; imu.sample.yaw_valid=imu.sample.gyro_valid=0; have_yaw_rate=false;
    platform_gyro_select_baud(GYRO_RUN_BAUD);
    unsigned received=platform_gyro_probe();
    if (!received) {
        /* The slow port exists only for commissioning a factory-configured
           sensor. Always restore the operating baud, including on failure. */
        platform_gyro_select_baud(GYRO_FACTORY_BAUD);
        bool old_baud=(platform_gyro_probe()&GYRO_HAVE_BAUD)!=0;
        bool wrote=old_baud && platform_gyro_setting(0x69,0xb588) && platform_gyro_setting(0x04,7);
        platform_gyro_select_baud(GYRO_RUN_BAUD);
        if (!old_baud) return "IMUCFG NO BAUD REPLY check PC6-TX to sensor-RX and PC7-RX\r\n";
        if (!wrote) return "IMUCFG BAUD WRITE FAILED\r\n";
        received=platform_gyro_probe();
    }
    if (received!=verified) return "IMUCFG 230400 UNVERIFIED need BAUD readback and angle frames\r\n";
    if (!platform_gyro_setting(0x69,0xb588) || !platform_gyro_setting(0x00,0))
        return "IMUCFG SAVE TX FAILED\r\n";
    if (platform_gyro_probe()!=verified) return "IMUCFG POST-SAVE READBACK FAILED\r\n";
    return "IMUCFG baud=230400 verified=1 save_sent=1\r\n";
}
static bool set_imu_rate(uint16_t code) {
    return platform_gyro_setting(0x69,0xb588) && platform_gyro_setting(0x03,code);
}
static void configure_imu_max_rate(void) {
    const struct {uint16_t code; unsigned hz;} rates[]={{0x0d,1000},{0x0c,500},{0x0b,200}};
    uint16_t original,current;
    if (!platform_gyro_read_rate(&original)) {
        platform_uart_write("IMUCFG RATE NO REGISTER REPLY\r\n"); return;
    }
    imu.used=0; imu.sample.yaw_valid=imu.sample.gyro_valid=0; have_yaw_rate=false;
    unsigned angle=0,gyro_hz=0;
    for (unsigned i=0;i<sizeof rates/sizeof rates[0];++i) {
        if (!set_imu_rate(rates[i].code) || !platform_gyro_read_rate(&current) || current!=rates[i].code)
            continue;
        platform_gyro_measure(&angle,&gyro_hz);
        char msg[110];
        snprintf(msg,sizeof msg,"IMUCFG RATE TRY code=%u target_hz=%u angle_hz=%u gyro_hz=%u\r\n",
                 (unsigned)current,rates[i].hz,angle,gyro_hz);
        platform_uart_write(msg);
        unsigned low=rates[i].hz*95u/100u,high=rates[i].hz*105u/100u;
        if (angle<low || angle>high || gyro_hz<low || gyro_hz>high) continue;
        bool saved=platform_gyro_setting(0x69,0xb588) && platform_gyro_setting(0x00,0);
        bool readback=platform_gyro_read_rate(&current) && current==rates[i].code;
        snprintf(msg,sizeof msg,"IMUCFG RATE %s target_hz=%u angle_hz=%u gyro_hz=%u save_sent=%u\r\n",
                 saved && readback ? "VERIFIED":"SAVE UNVERIFIED",rates[i].hz,angle,gyro_hz,(unsigned)saved);
        platform_uart_write(msg);
        return;
    }
    bool restored=set_imu_rate(original) && platform_gyro_read_rate(&current) && current==original;
    platform_uart_write(restored ? "IMUCFG RATE UNSUPPORTED ORIGINAL RESTORED\r\n":
                                   "IMUCFG RATE UNSUPPORTED RESTORE UNVERIFIED\r\n");
}
void app_console_byte(uint8_t ch,uint32_t now) {
    if (ch!='\r' && ch!='\n') { if (line_len<sizeof line) line[line_len++]=(char)ch; return; }
    if (line_len && line_len<sizeof line) {
        line[line_len]=0;
        if (memchr(line,0,line_len)) {line_len=0;return;}
        if (wheel_cfg.id && strcmp(line,"stop") && strcmp(line,"status") &&
            strcmp(line,"row220 status") && strcmp(line,"x5status")) {
            if (!strncmp(line,"row220 torque ",14))
                platform_uart_write("ROWTORQUE REFUSED BUSY_OR_FEEDBACK\r\n");
            else platform_uart_write("ROWCFG result=BUSY\r\n");
            line_len=0; return;
        }
        if (course_pick_line(line,now)) {
            line_len=0; return;
        }
        if (line_len>=48 && strncmp(line,"row220 jog ",11)) {line_len=0;return;}
        if (!strncmp(line,"row220 stall-read ",18)) cfg_start(now,line+18,false);
        else if (!strncmp(line,"row220 stall-off ",17)) cfg_start(now,line+17,true);
        else if (!strncmp(line,"row220 torque ",14)) torque_start(now,line+14);
        else if (!strcmp(line,"row220 inspect") || !strncmp(line,"row220 upper ",13)) {
            bool axis_read=line[7]=='u';
            unsigned node=0;
            unsigned long ticket=0;
            char extra;
            if (axis_read && (sscanf(line+13,"%u %lu %c",&node,&ticket,&extra)!=2 || node<1 || node>6 || !ticket)) {
                platform_uart_write("ROWUPPER INVALID\r\n");
                line_len=0; return;
            }
            char msg[112];
            if (inspect_pending || state==RUN || state==STOPPING || x5.current.job || x5_bench_locked(&x5) ||
                pick_port.controller || manual.request || key_raw || key_held || bus.mode!=BASE_OFF ||
                !row_wheels_still(now) ||
                !(axis_read ? upper_pick_inspect_axis((uint8_t)node,now) : upper_pick_inspect_stow(now))) {
                if (axis_read) {
                    snprintf(msg,sizeof msg,"ROWUPPER id=%u ticket=%lu result=BUSY\r\n",node,ticket);
                    platform_uart_write(msg);
                } else platform_uart_write("ROW220 INSPECT REFUSED require idle, fresh zero wheel speeds and free CAN2\r\n");
            } else {
                inspect_pending=true;
                inspect_axis=node;
                inspect_ticket=ticket;
                if (!axis_read) platform_uart_write("ROW220 INSPECT READING ID3\r\n");
            }
        }
        else if (!strcmp(line,"row220 arm right"))
            platform_uart_write("ROW220 KEYS DEFAULT RIGHT\r\n");
        else if (!strcmp(line,"row220 arm left"))
            platform_uart_write("ROW220 KEYS USE RIGHT; serial left pass: row220 left\r\n");
        else if (!strcmp(line,"row220 mode") || !strcmp(line,"row220 mode open") || !strcmp(line,"row220 mode ridges")) {
            if (strcmp(line,"row220 mode")) {
                if (first_feedback_pending || state==RUN || state==STOPPING || bus.mode!=BASE_OFF || !row_wheels_still(now) ||
                    key_raw || key_held || x5.current.job || x5_bench_locked(&x5) || pick_port.controller || upper_pick_busy()) {
                    platform_uart_write("ROW220 MODE REFUSED require idle and fresh zero wheel speeds\r\n");
                    line_len=0; return;
                }
                row_open_selected=!strcmp(line,"row220 mode open");
            }
            platform_uart_write(row_open_selected?"ROW220 KEY MODE OPEN\r\n":"ROW220 KEY MODE RIDGES\r\n");
        }
        else if (!strcmp(line,"row220 remote"))
            platform_uart_write("ROWREMOTE start=1 stop=1 jog_min_mm=20 jog_max_mm=1000 jog_forward=1 power=1 jog_right2200=1 ridge_jog=1 ridge_bidir=1 train=1 score5=1 jog_speed_max_mm_s=650 jog_torque_max_ma=5000 train_adaptive_mm=3000 train_adaptive_speed_max_mm_s=550 jog_long=1 jog_auto_pick=1 upper_read=1 lean=1 rolling_pick=1\r\n");
        else if (!strncmp(line,"row220 lean ",12)) {
            char *end;
            long mm=strtol(line+12,&end,10);
            if (line[12]<'0' || line[12]>'9' || *end || mm<0 || mm>80)
                platform_uart_write("ROWLEAN REFUSED 0..80 mm\r\n");
            else if (mm && mission==ROW220 && state==RUN)
                platform_uart_write("ROWLEAN REFUSED automatic row uses locked heading\r\n");
            else {
                patrol.lean_target_mm=(float)mm;
                char msg[64];
                snprintf(msg,sizeof msg,"ROWLEAN target=%ld offset=%d\r\n",mm,(int)lroundf(patrol.lean_offset_mm));
                platform_uart_write(msg);
            }
        }
        else if (!strcmp(line,"row220 rolling on") || !strcmp(line,"row220 rolling off")) {
            if (state==RUN || state==STOPPING)
                platform_uart_write("ROWROLLING REFUSED busy\r\n");
            else {
                row_rolling_pick_selected=!strcmp(line,"row220 rolling on");
                patrol.rolling_pick=row_rolling_pick_selected;
                platform_uart_write(row_rolling_pick_selected?"ROWROLLING on\r\n":"ROWROLLING off\r\n");
            }
        }
        else if (!strcmp(line,"row220 learn")) report_jog_learning();
        else if (!strcmp(line,"row220 learn save")) jog_learning_save(now);
        else if (!strncmp(line,"row220 train ",13)) training_command(now,line+13);
        else if (!strncmp(line,"row220 jog ",11)) start_jog(now,line+11,false,0);
        else if (!strncmp(line,"row220 traction ",16)) report_start_window(line+16);
        else if (!strcmp(line,"row220 lasers")) report_row_lasers(now);
        else if (!strcmp(line,"row220 power")) {
            if (!power_idle() || power_read.id || fw_sync.id) platform_uart_write("ROWPOWER BUSY\r\n");
            else {memset(&power_read,0,sizeof power_read);power_read.id=1;power_read.since=now;
                  platform_uart_write("ROWPOWER READ ID1..4\r\n");}
        }
        else if (!strncmp(line,"row220 fw x ",12) && line[12]>='1' && line[12]<='4' && !line[13]) {
            uint8_t id=(uint8_t)(line[12]-'0');
            if (!bus.c.x_firmware) {
                platform_uart_write("ROWFW REFUSED chassis firmware mode\r\n");
            } else if (!power_idle() || !known_wheels_still(now) || power_read.id || wheel_cfg.id ||
                fw_sync.id || training.active || manual.request || inspect_pending ||
                upper_pick_busy() || pick_port.controller || key_raw || key_held) {
                platform_uart_write("ROWFW REFUSED busy\r\n");
            } else {
                fw_sync_start_range(now,id,id,true,bus.c.x_firmware,true);
                char msg[40];
                snprintf(msg,sizeof msg,"ROWFW TARGET X id=%u\r\n",id);
                platform_uart_write(msg);
            }
        }
        else if (!strcmp(line,"row220 fw x") || !strcmp(line,"row220 fw emm")) {
            bool want_x=!strcmp(line,"row220 fw x");
            if (!power_idle() || !row_wheels_still(now) || power_read.id || wheel_cfg.id ||
                fw_sync.id || training.active || manual.request || inspect_pending ||
                upper_pick_busy() || pick_port.controller || key_raw || key_held) {
                platform_uart_write("ROWFW REFUSED busy\r\n");
            } else {
                BaseConfig c=bus.c; NavConfig n=bus.nav;
                c.x_firmware=want_x;
                c.wire_per_rpm=want_x ? 10u : 1u;
                c.wire_limit=want_x ? 7000u : 700u;
                c.x_accel=BASE_X_ACCEL_CRUISE;
                c.emm_accel=BASE_EMM_ACCEL_CRUISE;
                c.skip_unchanged_velocity=true;
                base_init(&bus,&c,&n);
                fw_sync_start(now,want_x,true);
                platform_uart_write(want_x ? "ROWFW TARGET X\r\n" : "ROWFW TARGET EMM\r\n");
            }
        }
        else if (!strcmp(line,"row220 scale") || !strncmp(line,"row220 scale ",13))
            lateral_calibration(line+12,now);
        else if (!strcmp(line,"row220 start right")) {
            if (state==RUN && mission==ROW220 && row_right_trigger && patrol.direction==-1)
                platform_uart_write("ROWREMOTE ALREADY ACTIVE\r\n");
            else if (key_raw || key_held || first_feedback_pending)
                platform_uart_write("ROW220 REFUSED release physical keys\r\n");
            else if (state==RUN || state==STOPPING || inspect_pending || manual.request || bus.monitor_stopped)
                platform_uart_write("ROW220 REFUSED controller busy\r\n");
            else {
                start_row220(now,-1,true,row_open_selected);
                if (state==RUN) platform_uart_write("ROWREMOTE STARTED\r\n");
            }
        }
        else if (!strcmp(line,"row220 start open right")) {
            if (key_raw || key_held || bus.mode!=BASE_OFF || !row_wheels_still(now))
                platform_uart_write("ROW220 REFUSED require released keys and fresh zero wheel speeds\r\n");
            else start_row220(now,-1,true,true);
        }
        else if (!strcmp(line,"row220 left") || !strcmp(line,"row220 right"))
            start_row220(now,!strcmp(line,"row220 left") ? 1 : -1,false,false);
        else if (!strcmp(line,"row220 can")) {report_base_fault();report_base_wheels(now);}
        else if (!strcmp(line,"row220 drive")) {
            if (mission==BASE_JOG) { report_row_drive(now); report_ridge_line(now); }
            else {
                if (mission==ROW220) report_row_drive(now);
                if (mission==ROW220 ? !patrol.open_field : !row_open_selected) report_ridge_line(now);
                else if (mission!=ROW220) platform_uart_write("ROWDRV no open-field run\r\n");
            }
        }
        else if (!strcmp(line,"row220 status")) {
            if (first_feedback_pending) report_first_feedback("WAIT FIRST FEEDBACK");
            else if (mission==ROW220 || mission==BASE_JOG) report(now);
            else if (state==RUN || state==STOPPING) platform_uart_write("ROW220 OTHER TASK ACTIVE\r\n");
            else platform_uart_write(row_open_selected?"ROW220 KEYS DEFAULT RIGHT mode=OPEN\r\n":"ROW220 KEYS DEFAULT RIGHT mode=RIDGES\r\n");
        }
        else if (!strcmp(line,"pickstatus 3")) report_pc_pick(3);
        else if (!strcmp(line,"pickstatus 4")) report_pc_pick(4);
        else if (!strcmp(line,"bench1 arm")) {
            X5Feedback f=x5_feedback(now);
            if (x5_bench_arm(&x5,now,f.can_bench)) {
                key_armed=false; manual.request=false;
                platform_uart_write("BENCH1 ARMED 90000ms one job\r\n");
            } else platform_uart_write("BENCH1 REFUSED check READY IMU keys and x5status\r\n");
        }
        else if (!strcmp(line,"bench1 cancel")) {
            x5_bench_cancel(&x5,&x5_io);
            platform_uart_write("BENCH1 CANCEL\r\n");
        }
        else if (!strcmp(line,"x5status")) {
            X5Feedback f=x5_feedback(now);
            VisionPacket m=x5_motion(&x5,&f);
            X5Job *last=&x5.history[(x5.history_next+7u)%8u];
            char msg[220];
            snprintf(msg,sizeof msg,"X5 rev=" ROUTE_REV " eth=%s peer=%u bench=%s job=%lu flags=%u wheel_age=%u vFL=%d/%d yaw10=%d rate10=%d arm=%s last=%lu result=%u\r\n",
                     pick_eth_mac_state(),(unsigned)pick_eth_net_peer(),x5.current.bench?"ACTIVE":x5.bench_armed?"ARMED":"OFF",
                     (unsigned long)m.job,m.status,m.age_ms,m.xyz[0],m.xyz[1],
                     m.xyz[2],m.claw[2],upper_pick_phase(),(unsigned long)last->job,last->result);
            platform_uart_write(msg);
            uint8_t voltage_id;
            uint16_t voltage_mv;
            upper_pick_voltage_fault(&voltage_id,&voltage_mv);
            if (voltage_id) {
                snprintf(msg,sizeof msg,"UPPERFAULT BUS_VOLTAGE id=%u mv=%u\r\n",voltage_id,voltage_mv);
                platform_uart_write(msg);
            }
        }
        else if (!strcmp(line,"beat")) trial.lease_ms=now;
        else if (!strncmp(line,"cfg ",4)) configure(line+4);
        else if (!strcmp(line,"shuttle")) start(now,SHUTTLE);
        else if ((!strcmp(line,"series20") || !strcmp(line,"series10")) && state!=RUN && state!=STOPPING) {
            start(now,SHUTTLE);
            if (state==RUN && mission==SHUTTLE) {
                trial.series=true; trial.pair_limit=!strcmp(line,"series10")?10u:20u;
                trial.leg=0; trial.dir=-1;
                arc.row.travel_left=true; arc.row.slip=shuttle_slip_prior(true);
            }
        }
        else if (!strncmp(line,"next ",5)) {
            char *end; long n=strtol(line+5,&end,10);
            if (!*end && n>=1 && n<=(long)trial.pair_limit && state==RUN && trial.series &&
                trial.waiting && n==(long)trial.leg/2+1) {
                trial.released=true; platform_uart_write("NEXT OK\r\n");
            }
        }
        else if (!strcmp(line,"shcheck") && state!=RUN && state!=STOPPING) {
            rows_laser_set_mask(ALL_LASERS); platform_uart_write("SHCHECK " ROUTE_REV "\r\n");
        }
        else if (!strncmp(line,"leg ",4) || !strncmp(line,"met ",4) || !strncmp(line,"lin ",4) || !strncmp(line,"pau ",4)) {
            char *end; long seq=strtol(line+4,&end,10);
            if (!*end && seq>0) {
                const TrialResult *r=&trial.latest[((unsigned)seq-1u)%40u];
                if (r->seq==(unsigned)seq) {
                    if (line[0]=='p') {
                        char message[40];
                        snprintf(message,sizeof message,"PAU %u %u\r\n",r->seq,r->pauses);
                        platform_uart_write(message);
                    } else if (line[1]=='i') {
                        char msg[90];
                        snprintf(msg,sizeof msg,"LIN %u rms=%u peak=%u n=%u\r\n",r->seq,r->line_rms,r->line_peak,r->line_frames);
                        platform_uart_write(msg);
                    } else if (line[0]=='m') print_metrics(r); else print_leg(r);
                }
            }
        }
        else if (!strcmp(line,"status") || !strcmp(line,"laser")) report(now);
        else if ((!strcmp(line,"arctest") || !strcmp(line,"stopright"))) start(now,ARC_FIRST);
        else if (!strcmp(line,"rightonly") || !strcmp(line,"righttest")) start(now,RIGHT_ONLY);
        else if (!strcmp(line,"rowhist")) {
            if (!row_number) platform_uart_write("ROWHIST empty\r\n");
            history_next=row_number;
            history_remaining=row_number<HISTORY_COUNT ? row_number : HISTORY_COUNT;
            history_sent_ms=now-90u;
        }
        else if (!strcmp(line,"rowdiag")) {
            char msg[176];
            snprintf(msg,sizeof msg,"ROWDIAG gyro_wait=%u wheel_wait=%u cmd_low=%u enc_low=%u bridge=%lu range_wait=%lu max_fix_gap_ms=%lu\r\n",
                row_diag.gyro_waits,row_diag.wheel_waits,row_diag.command_lows,row_diag.encoder_lows,
                (unsigned long)arc.row.bridge_episodes,(unsigned long)arc.row.range_waits,
                (unsigned long)arc.row.max_fix_gap_ms);
            platform_uart_write(msg);
        }
        else if (!strcmp(line,"rowstat")) {
            char summary[272];
            snprintf(summary,sizeof summary,"ROW Fmin/max=%u/%u Fframes=%lu Rlast=%u Rframes=%lu near=%u rear_assists=%lu slope_permille=%d trim_reversals=%u cmdF=%d/%d encF=%d/%d row=%s reason=%s\r\n",
                arc.row.front_min,arc.row.front_max,(unsigned long)arc.row.front_hits,arc.row.last_right,
                (unsigned long)arc.row.right_hits,arc.row.near_frames,(unsigned long)arc.row.rear_assists,
                (int)(1000.f*arc.row.wall_slope),arc.row.reversals,
                arc.row.min_forward_cmd,arc.row.max_forward_cmd,arc.row.min_forward_feedback,arc.row.max_forward_feedback,
                arc.row.reason ? arc.row.reason : "IDLE",reason);
            platform_uart_write(summary);
        }
        else if (!strcmp(line,"straight")) start(now,STRAIGHT_ONLY);
        else if (!strcmp(line,"course")) start(now,FULL_COURSE);
        else if (!strcmp(line,"entrytest")) start(now,TEST_ENTRY);
        else if (!strcmp(line,"progress")) report_manual();
        else if (!strncmp(line,"mset ",5) && state!=RUN && state!=STOPPING) {
            unsigned done,pairs; int ref; char tail;
            if (sscanf(line+5,"%u %u %d %c",&done,&pairs,&ref,&tail)==3 &&
                pairs && pairs<=20 && done<=2*pairs && ref>=-18000 && ref<=18000) {
                manual.request=false; manual.done=done; manual.pairs=pairs; manual.ref=ref;
                save_manual(); report_manual();
            } else platform_uart_write("MSET ERROR\r\n");
        }
        else if (!strcmp(line,"stop")) {
            if (wheel_cfg.id && wheel_cfg.torque_ma) cfg_end("CANCELLED",now);
            training_stop("UART");
            if (first_feedback_pending) {
                first_feedback_pending=false; reason="UART CANCEL FIRST FEEDBACK";
                report_first_feedback("UART CANCEL FIRST FEEDBACK");
            }
            manual.request=false; stop_pc_pick(now); finish("UART",false);
        }
        else if (!strcmp(line,"trace")) { dump_index=0; dump_end=records; if (!records) report(now); }
        else if (!strcmp(line,"rowcheck") && state!=RUN && state!=STOPPING) {
            rows_laser_set_mask(ROW_LASERS);
            report(now);
        }
        else if ((!strcmp(line,"tofscan") || !strcmp(line,"tofreset")) && state!=RUN && state!=STOPPING) {
            bool restart=!strcmp(line,"tofreset");
            LaserProbe p=rows_laser_probe(restart);
            char msg[144];
            snprintf(msg,sizeof msg,"%s reset=%02X mux=%02X sel=%02X ack=%02X rd=%02X ok=%02X ID/boot 0=%04X/%02X 3=%04X/%02X 4=%04X/%02X 7=%04X/%02X\r\n",
                restart?"TOFRESET":"TOFSCAN",(unsigned)p.reset_sent,(unsigned)p.mux_address,(unsigned)p.selected,(unsigned)p.acknowledged,
                (unsigned)p.read_ok,(unsigned)p.identified,(unsigned)p.id[0],(unsigned)p.boot[0],
                (unsigned)p.id[3],(unsigned)p.boot[3],(unsigned)p.id[4],(unsigned)p.boot[4],
                (unsigned)p.id[7],(unsigned)p.boot[7]);
            platform_uart_write(msg);
        }
        else if (!strcmp(line,"tofmap")) {
            char msg[72];
            snprintf(msg,sizeof msg,"TOFMAP F/B/L/R=CH%u/CH%u/CH%u/CH%u\r\n",
                     (unsigned)LASER_CH_FRONT,(unsigned)LASER_CH_REAR,
                     (unsigned)LASER_CH_LEFT,(unsigned)LASER_CH_RIGHT);
            platform_uart_write(msg);
        }
        else if (!strcmp(line,"tofdiag")) {
            NavRange ray[NAV_SENSOR_COUNT];
            rows_laser_snapshot(ray);
            char msg[196];
            snprintf(msg,sizeof msg,"TOF bits F/B/L/R weak=%X idle=%X SDA/SCL=%X frame_age_ms=%lu/%lu/%lu/%lu raw_status=%d/%d/%d/%d recoveries=%u/%u/%u/%u\r\n",
                (unsigned)rows_laser_weak_mask(),(unsigned)rows_laser_stopped_mask(),(unsigned)rows_laser_bus_lines(),
                (unsigned long)(now-ray[0].stamp_ms),(unsigned long)(now-ray[1].stamp_ms),
                (unsigned long)(now-ray[2].stamp_ms),(unsigned long)(now-ray[3].stamp_ms),
                rows_laser_raw_status(NAV_FRONT),rows_laser_raw_status(NAV_REAR),rows_laser_raw_status(NAV_LEFT),rows_laser_raw_status(NAV_RIGHT),
                rows_laser_recoveries(NAV_FRONT),rows_laser_recoveries(NAV_REAR),rows_laser_recoveries(NAV_LEFT),rows_laser_recoveries(NAV_RIGHT));
            platform_uart_write(msg);
        }
        else if (!strcmp(line,"health")) {
            GyroRxStats g; char msg[144];
            platform_read_gyro_stats(&g,false);
            snprintf(msg,sizeof msg,"HEALTH uptime=%lu reset=%08lX gyro_ore=%lu gyro_err=%lu gyro_drops=%lu max_tick_ms=%lu\r\n",
                (unsigned long)now,(unsigned long)g.reset_flags,(unsigned long)g.overruns,
                (unsigned long)g.line_errors,(unsigned long)g.queue_drops,(unsigned long)g.tick_gap_ms);
            platform_uart_write(msg);
        }
        else if (!strcmp(line,"imu baud 230400") || !strcmp(line,"imu rate max")) {
            if (!power_idle() || !row_wheels_still(now) || upper_pick_busy() || pick_port.controller ||
                training.active || manual.request || inspect_pending || key_raw || key_held || power_read.id)
                platform_uart_write("IMUCFG BUSY\r\n");
            else if (!strcmp(line,"imu rate max")) configure_imu_max_rate();
            else platform_uart_write(configure_imu_230400());
        }
        else if (!strcmp(line,"imu")) {
            char msg[300];
            GyroRxStats g; platform_read_gyro_stats(&g,false);
            snprintf(msg,sizeof msg,"IMU yaw_cdeg=%d age_ms=%lu frames=%lu gyro_frames=%lu board_ms=%lu baud=%lu probe=%lu drops=%lu ore=%lu bad=%lu dma_idle=%lu dma_errors=%lu line_errors=%lu control_yaw_cdeg=%d wheel_backup=%u\r\n",
                (int)(100*imu.sample.yaw_deg),(unsigned long)(imu.sample.yaw_valid ? now-imu.sample.yaw_ms : UINT32_MAX),
                (unsigned long)imu.sample.yaw_seq,(unsigned long)imu.sample.gyro_seq,(unsigned long)now,
                (unsigned long)g.baud,(unsigned long)g.probe,(unsigned long)g.queue_drops,
                (unsigned long)g.overruns,(unsigned long)imu.checksum_errors,
                (unsigned long)g.dma_idle,(unsigned long)g.dma_errors,(unsigned long)g.line_errors,
                (int)lroundf(-100.f*yaw_error),heading.wheel_only ? 1u : 0u);
            platform_uart_write(msg);
        }
    }
    line_len=0;
}
void app_can_poll(uint32_t now) {
    if (!x5_bench_locked(&x5) && bus.mode != BASE_OFF)
        base_poll(&bus, now, platform_can_send, NULL);
}
void app_course_tick(uint32_t now,uint8_t mask) {
    keys(now,mask);
    tick_first_feedback(now);
    rows_laser_poll(now);
    bool row_running=state==RUN && mission==ROW220;
    bool approaching=row_running && patrol.phase==RW_APPROACH;
    /* Keep X42S 0xF6 velocity cadence >= 10 ms (ROW220) / 20 ms (BASE_JOG)
       so the drive's internal RPM ramp can advance between setpoint updates. */
    uint32_t control_period=approaching ? ROW_APPROACH_PERIOD_MS : PERIOD_MS;
    bus.c.period_ms=row_running ? ROW_SCOUT_CAN_PERIOD_MS : BASE_CAN_PERIOD_MS;
    bool manual_launch=state==RUN && mission==BASE_JOG && patrol.jog_manual_launch && !jog_tracking.launch_released;
    bool crisp_brake=bus.sync_zero || (approaching || (row_running && patrol.fine_since!=0u)) ||
                     (state==RUN && mission==BASE_JOG && jog_end_coast);
    bus.c.emm_accel=BASE_EMM_ACCEL_CRUISE;
    bus.c.x_accel=crisp_brake ? BASE_X_ACCEL_BRAKE : BASE_X_ACCEL_CRUISE;
    if (manual_launch && !crisp_brake) {
        bus.c.emm_accel=jog_recovery.phase==JOG_RECOVERY_IDLE ? BASE_EMM_ACCEL_LAUNCH : BASE_EMM_ACCEL_RECOVERY;
        bus.c.x_accel=jog_recovery.phase==JOG_RECOVERY_IDLE ? BASE_X_ACCEL_LAUNCH : BASE_X_ACCEL_RECOVERY;
    }
    if (state==RUN && now-control_ms>=control_period) {
        float dt=clamp((now-control_ms)*.001f,0,.05f);
        control_ms=now; tick_run(now,dt);
    }
    if (!x5_bench_locked(&x5)) {
        base_poll(&bus,now,platform_can_send,NULL);
        /* Explicit idle power reads own 3A until complete. Continue normal
           speed feedback for remote and vision start during those queries. */
        if (!wheel_cfg.id && !fw_sync.id) base_idle_wheel_poll(&bus,now,platform_can_send,NULL,!power_read.id);
    }
    fw_sync_poll(now);
    power_poll(now);
    cfg_poll(now);
    jog_load_poll(now);
    if (trace_leg.active && mission==BASE_JOG && (state==RUN || state==STOPPING) &&
        (now-training_trace_ms>=100u || (state==STOPPING && !trace_leg.stop_seen)))
        report_training_trace(now);
    if (mission==BASE_JOG && state==RUN && now-jog_drive_report_ms>=200u) {
        jog_drive_report_ms=now;
        report_row_drive(now);
    }
    if (history_remaining && now-history_sent_ms>=90u) {
        const RowRecord *h=&history[history_next%HISTORY_COUNT];
        if (h->number==history_next) print_row_record(h);
        --history_next;
        --history_remaining;
        history_sent_ms=now;
    }
    if (state==STOPPING && bus.stop_confirmed) {
        if (mission==ROW220) rows_laser_set_mask(ALL_LASERS);
        arc.measured_f=arc.measured_r=0;
        if (mission==STRAIGHT_ONLY) { straight.wheel_speed=0; straight.right=0; }
        state=complete_run && !bus.fault ? DONE : STOPPED;
        if (mission==BASE_JOG) jog_end_ms=now;
        if (bus.fault) reason="CAN";
        if (trace_leg.active && mission==BASE_JOG) report_training_trace(now);
        if (training.leg) {
            if (state==DONE && !strcmp(reason,"END")) {
                if (jog_learn_completed() && training.sample_s>=.60f) {
                    unsigned side=patrol.direction>0;
                    float prior=training.bias[side];
                    float update=.5f*(training.trim_sum/training.sample_s-prior);
                    training.bias[side]=clamp(prior+clamp(update,-1.f,1.f),-3.f,3.f);
                }
                training.next=-patrol.direction;
                training.leg=false;
            } else training_cancel();
        }
        report(now);
    }
    if (dump_index<dump_end && now-dump_ms>=65) {
        unsigned i=dump_index++, k=logbook[i].step;
        char msg[120];
        if (path[k].kind==ENTRY)
            snprintf(msg,sizeof msg,"COURSE6 END step=%u lane=6 ENTRY mm=%d ray=%d peak_fwd_mm_s=%d at_right_mm_s=%d\r\n",
                k,logbook[i].travel,logbook[i].ray,entry_peak_mm_s,entry_exit_mm_s);
        else
            snprintf(msg,sizeof msg,"COURSE6 END step=%u lane=%u %s mm=%d ray=%d\r\n",
                k,path[k].lane,kinds[path[k].kind],logbook[i].travel,logbook[i].ray);
        platform_uart_write(msg); dump_ms=now;
    }
    if (state==RUN && now-report_ms>=500) { report_ms=now; report(now); }
    platform_ready_led(state!=RUN && state!=STOPPING && wit_imu_yaw_fresh(&imu,now,300));
    X5Feedback f=x5_feedback(now);
    bool route_owns=mission==ROW220 && (state==RUN || state==STOPPING);
    bool rolling_ok=patrol.rolling_pick && patrol.phase==RW_PICKING && state==RUN &&
                    bus.mode==BASE_CYCLE && !bus.fault && fabsf(wit_imu_wrap_deg(imu.sample.yaw_deg-yaw0))<=15.f;
    bool row_still=patrol.phase==RW_WAIT ? bus.mode==BASE_OFF : (patrol.resting || rolling_ok) && patrol.pose_valid;
    if (upper_ready) upper_pick_step(now,inspect_pending ? bus.mode==BASE_OFF && row_wheels_still(now) :
                                     route_owns ? row_still : f.settled);
    if (route_owns && patrol.target_id) {
        char event[248];
        if (upper_pick_take_step(event,sizeof event,patrol.run_id,patrol.target_id)) platform_uart_write(event);
    }
    if (inspect_pending && !upper_pick_busy()) {
        inspect_pending=false;
        if (inspect_axis) {
            char data[146],msg[192];
            upper_pick_axis_report(data,sizeof data);
            snprintf(msg,sizeof msg,"ROWUPPER id=%u ticket=%lu %s\r\n",inspect_axis,inspect_ticket,data);
            platform_uart_write(msg);
            inspect_axis=0;
        } else report_stow();
    }
    x5_station_tick(&x5,&x5_io,now,upper_pick_busy(),upper_pick_fault() || bus.fault);
    bus.monitor_stopped=x5.current.job!=0u && !x5.current.bench;
    if (pick_eth_net_peer() && now-x5_report_ms>=50u) {
        if (mission==ROW220 && patrol.run_id) {
            RowSnapshot rs=row_snapshot(now);
            row_wire_publish(&row_io,&rs);
            record_row_detail(&rs);
        }
        VisionPacket m=x5_motion(&x5,&f);
        send_x5(&m);
        x5_report_ms=now;
    } else if (pending_row_detail.op) {
        /* Two Ethernet TX descriptors already carry STATE and MOTION together.
           Offer this optional packet on a later tick, with the original board
           stamp, without waiting on DMA or displacing either existing packet. */
        if (state!=RUN || mission!=ROW220 || patrol.run_id!=pending_row_detail.job ||
            now-pending_row_detail.seq>=50u || pick_eth_net_send(&pending_row_detail))
            pending_row_detail.op=0;
    }
}
