/* Exercise the production course tick, packet dispatch, CAN1 scheduler, four
 * simulated wheel encoders, and station logic without accessing hardware. */
#include "course_app.c"
#include <assert.h>

static uint32_t sim_ms,nonce,arm_done;
static int wheel[5],staged[5];
static bool sim_fw_x[5]={false,true,true,true,true};
static bool sim_fw_turbo[5];
static unsigned fw_switch_count,fw_cfg_writes,fw_pid_writes,fw_stiff_writes;
static uint8_t sim_x_cfg[5][35],sim_x_pid[5][17],tune_buf[35],tune_reply_id,tune_reply_op;
static uint8_t sim_emm_ack_mode[5]={0,1,1,1,1};
static bool drop_fw_cfg_ack, ignore_fw_cfg_write;
static uint8_t ignore_fw_pid_mask, ignore_fw_stiff_mask;
static uint32_t sim_x_stiff[5];
static bool sim_x_tune_ready;
static double turns[5];
static bool queued,at_home=true,empty_next,park_fails,range_on=true;
static float physical_midline_mm=25.f;
static float rear_range_bias_mm;
static uint32_t rear_range_age_ms;
static int alignment_fixture;
static uint32_t held_stamp;
static bool sample_moving_ranges;
static bool emit_score_sim;
static bool inconsistent_range_rates;
static float lateral_slip_ratio;
static NavRange captured_faces[2], custom_rays[4];
static bool custom_lasers;
static float ground_x,ground_right_mm,ground_yaw;
static float fixture_yaw_rate;
static float turn_bias_at_500;
static bool feed_rate;
static bool imu_on=true;
static uint8_t withhold_speed;
static uint8_t locked_wheel_mask;
static uint8_t reversed_wheel_mask;
static int fixture_rpm_limit;
static bool audit_start_orders;
static int synced_order[4];
static uint32_t expected_area[4][2], audited_replies;
static char traction_reply[236];
static char key_feedback_line[132],ridge_line[170],fw_sync_reply[96];
static float simulated_yaw=33.f;
static uint8_t laser_mask;
static uint8_t sim_keys;
static unsigned inspect_calls, inspect_reports;
static unsigned training_trace_count,training_stop_trace_count,training_candidate_count;
static unsigned last_trace_valid;
static int last_trace_gaps[2];
static bool fault_logged;
static bool bad_endpoint_logged;
static bool open_drive_logged;
static unsigned arm_calls,nonzero_syncs;
static bool inject_rr_start_flag;
static unsigned stop_requests,e2_replies,upper_aborts;
static uint8_t launch_accel_mask;
static uint8_t reject_stop_mask;
static uint8_t protected_mask;
static bool fail_probe_once, probe_no_ack, arm_motion_fault;
static unsigned stow_queries;
static unsigned right_states;
static char remote_reply[288],laser_reply[80];
static char jog_reply[240];
static char learn_reply[256];
static char train_reply[256];
static char wheel_reply[100];
static uint32_t saved_scale;
static uint32_t saved_learning;
static unsigned learning_writes;
static mc_frame_t ack;
static VisionPacket receipt;

static mc_frame_t power_request;
static unsigned power_requests;
static char power_reply[160],guard_reply[100];
static mc_frame_t load_reply;
static unsigned load_requests,load_reports,load_wheels[2];
static bool load_busy,load_drop;
static unsigned loaded_wheel;
static uint32_t last_load_cycle;

/* E/X firmware configuration fixture (31B Emm or 35B X). */
static uint8_t config_id,config_response,config_bytes[35],config_written[35];
static unsigned config_reads,config_frames;
static bool corrupt_config_readback,drop_config_ack,drop_middle_fragment;
static char config_result[160];
static unsigned torque_target,torque_missing_id,torque_changed,torque_limit[5];
static char torque_result[5][72],torque_summary[72];
static bool handle_config_request(const mc_frame_t *f) {
    bool is_x=config_bytes[0]==0x25u;
    unsigned clen=is_x ? 35u : 31u;
    unsigned cur_off=is_x ? 14u : 12u;
    unsigned stall_off=is_x ? 25u : 21u;
    if (torque_target && (f->data[0]==0x42 || f->data[0]==0x45)) {
        unsigned id=f->id>>8;
        assert(id>=1 && id<=4 && !(f->id&255) && !config_response);
        config_id=(uint8_t)id;
        if (f->data[0]==0x42) {
            assert(f->dlc==3 && f->data[1]==0x6c && f->data[2]==0x6b);
            if (id==torque_missing_id) return true;
            if (!is_x) config_bytes[18]=(uint8_t)id;
            config_bytes[cur_off]=(uint8_t)(torque_limit[id]>>8);
            config_bytes[cur_off+1]=(uint8_t)torque_limit[id];
        } else {
            assert(f->dlc==6 && f->data[1]==0x66 && f->data[2]==1 && f->data[5]==0x6b);
            assert(256u*f->data[3]+f->data[4]==torque_target);
            torque_limit[id]=torque_target;
            torque_changed|=1u<<id;
        }
        config_response=f->data[0];
        return true;
    }
    if (torque_target) return false;
    if (!config_id) return false;
    assert(f->data[0]!=0xf3 && f->data[0]!=0xf6 && f->data[0]!=0xff);
    if (f->data[0]!=0x42 && f->data[0]!=0x48) return false;
    assert(f->id>>8==config_id && !config_response);
    if (f->data[0]==0x42) {
        assert((f->id&0xff)==0 && f->dlc==3 && f->data[1]==0x6c && f->data[2]==0x6b);
        ++config_reads;
        config_response=0x42;
    } else {
        unsigned part=f->id&0xff;
        unsigned last_dlc=is_x ? 8u : 4u;
        assert(part==config_frames && part<=4 && f->dlc==(part==4 ? last_dlc : 8u));
        memcpy(config_written+7*part,f->data+1,f->dlc-1);
        if (++config_frames==5) {
            for (unsigned i=0;i<clen;++i) {
                unsigned want=i==0 ? 0xd1 : i==1 ? 1 : ((!is_x && i==18) || i==stall_off) ? 0 : config_bytes[i];
                assert(config_written[i]==want);
            }
            config_bytes[stall_off]=0;
            if (corrupt_config_readback) ++config_bytes[stall_off+6];
            if (!drop_config_ack) config_response=0x48;
        }
    }
    return true;
}
static void deliver_config_response(void) {
    uint8_t op=config_response;
    config_response=0;
    if (op==0x42) {
        unsigned clen=config_bytes[0]==0x25u ? 35u : 31u;
        for (unsigned offset=0;offset<clen;offset+=7) {
            if (drop_middle_fragment && offset==7) continue;
            mc_frame_t reply={0};
            unsigned n=clen-offset;
            if (n>7) n=7;
            reply.id=(config_id<<8)|(offset/7); reply.dlc=(uint8_t)(n+1);
            reply.data[0]=op; memcpy(reply.data+1,config_bytes+offset,n);
            app_can_rx(&reply,sim_ms);
        }
    } else if (op==0x48 || op==0x45) {
        mc_frame_t reply={0};
        reply.id=config_id<<8; reply.dlc=3;
        reply.data[0]=op; reply.data[1]=2; reply.data[2]=0x6b;
        app_can_rx(&reply,sim_ms);
    }
}
static void init_sim_x_tune(bool factory) {
    static const uint8_t base_cfg[35]={
        0x25,0x18,0,1,1,2,2,0,0x10,1,0,0,4,0xb0,0x13,0x88,
        0x0b,0xb8,3,0xe8,5,7,0,1,0,0,0,4,0x11,0x94,0x13,0x88,0,8,0x6b
    };
    sim_x_tune_ready=true;
    for (unsigned id=1;id<=4;++id) {
        memcpy(sim_x_cfg[id],base_cfg,35);
        memset(sim_x_pid[id],0,17);
        fw_put_be32(&sim_x_pid[id][0],126640u);
        fw_put_be32(&sim_x_pid[id][4],126640u);
        fw_put_be32(&sim_x_pid[id][8],factory ? 15600u : X_TUNE_VKP);
        fw_put_be32(&sim_x_pid[id][12],factory ? 26u : X_TUNE_VKI);
        sim_x_pid[id][16]=0x6bu;
        sim_x_stiff[id]=factory ? 1560u : X_TUNE_STIFF;
        if (factory) {
            sim_x_cfg[id][25]=1u;
            fw_put_be16(&sim_x_cfg[id][14],3000u);
            fw_put_be16(&sim_x_cfg[id][26],8u);
            fw_put_be16(&sim_x_cfg[id][28],2200u);
            fw_put_be16(&sim_x_cfg[id][30],2000u);
        } else {
            sim_x_cfg[id][25]=X_TUNE_STALL_GUARD;
            fw_put_be16(&sim_x_cfg[id][14],X_TUNE_MAX_MA);
            fw_put_be16(&sim_x_cfg[id][26],X_TUNE_STALL_RPM);
            fw_put_be16(&sim_x_cfg[id][28],X_TUNE_STALL_MA);
            fw_put_be16(&sim_x_cfg[id][30],X_TUNE_STALL_MS);
        }
    }
}
static bool handle_fw_tune_request(const mc_frame_t *f) {
    if (!fw_sync.id || wheel_cfg.id || power_read.id || torque_target) return false;
    uint8_t op=f->data[0];
    unsigned id=f->id>>8;
    if (op!=0x42 && op!=0x48 && op!=0x21 && op!=0x4a && op!=0x23 && op!=0x4b) return false;
    if (!sim_x_tune_ready) init_sim_x_tune(false);
    assert(id>=1 && id<=4 && !tune_reply_op);
    if (op==0x42 || op==0x21 || op==0x23) {
        tune_reply_id=(uint8_t)id; tune_reply_op=op;
    } else if (op==0x48) {
        unsigned part=f->id&255u;
        bool is_x=sim_fw_x[id] && !sim_fw_turbo[id];
        unsigned len=is_x ? 35u : 31u;
        assert(part<=4u && f->dlc==(part==4u && !is_x ? 4u : 8u));
        memcpy(tune_buf+part*7u,f->data+1,f->dlc-1u);
        if (part==4u) {
            assert(tune_buf[0]==0xd1 && tune_buf[1]==1 && tune_buf[len-1u]==0x6b);
            if (!is_x) assert(tune_buf[CFG_ADDRESS]==0u);
            if (!ignore_fw_cfg_write) {
                if (is_x) memcpy(sim_x_cfg[id]+2,tune_buf+2,len-3u);
                else sim_emm_ack_mode[id]=tune_buf[CFG_EMM_ACK_MODE];
            }
            ++fw_cfg_writes;
            if (!drop_fw_cfg_ack) { tune_reply_id=(uint8_t)id; tune_reply_op=op; }
        }
    } else if (op==0x4a) {
        unsigned part=f->id&255u;
        assert(part<=2u && f->dlc==(part==2u ? 6u : 8u));
        memcpy(tune_buf+part*7u,f->data+1,f->dlc-1u);
        if (part==2u) {
            assert(tune_buf[0]==0xc3 && tune_buf[1]==1 && tune_buf[18]==0x6b);
            if (!(ignore_fw_pid_mask&(1u<<id))) memcpy(sim_x_pid[id],tune_buf+2,17);
            ++fw_pid_writes;
            tune_reply_id=(uint8_t)id; tune_reply_op=op;
        }
    } else if (op==0x4b) {
        assert(f->dlc==8u && f->data[1]==0x57 && f->data[2]==1 && f->data[7]==0x6b);
        if (!(ignore_fw_stiff_mask&(1u<<id))) sim_x_stiff[id]=fw_be32(&f->data[3]);
        ++fw_stiff_writes;
        tune_reply_id=(uint8_t)id; tune_reply_op=op;
    }
    return true;
}
static void deliver_tune_response(void) {
    uint8_t op=tune_reply_op, id=tune_reply_id;
    tune_reply_op=0;
    if (op==0x42 && (!sim_fw_x[id] || sim_fw_turbo[id])) {
        static const uint8_t emm_cfg[31]={
            0x21,0x15,0x19,2,2,2,0,0x10,1,0,4,0xb0,0x0c,0x80,0x0f,0xa0,
            5,7,1,0,1,1,0,8,0x0b,0xb8,7,0xd0,0,8,0x6b
        };
        uint8_t src[31]; memcpy(src,emm_cfg,sizeof src);
        src[18]=id;
        src[CFG_EMM_ACK_MODE]=sim_emm_ack_mode[id];
        for (unsigned off=0;off<31u;off+=7u) {
            mc_frame_t r={0};
            unsigned n=31u-off>7u ? 7u : 31u-off;
            r.id=((uint32_t)id<<8)|(off/7u); r.dlc=(uint8_t)(n+1u);
            r.data[0]=0x42u; memcpy(r.data+1,src+off,n);
            app_can_rx(&r,sim_ms);
        }
    } else if (op==0x42 || op==0x21) {
        const uint8_t *src=op==0x42 ? sim_x_cfg[id] : sim_x_pid[id];
        unsigned len=op==0x42 ? 35u : 17u;
        for (unsigned off=0;off<len;off+=7) {
            mc_frame_t r={0};
            unsigned n=len-off>7 ? 7 : len-off;
            r.id=((uint32_t)id<<8)|(off/7); r.dlc=(uint8_t)(n+1);
            r.data[0]=op; memcpy(r.data+1,src+off,n);
            app_can_rx(&r,sim_ms);
        }
    } else if (op==0x23) {
        mc_frame_t r={0};
        r.id=(uint32_t)id<<8; r.dlc=6; r.data[0]=0x23;
        fw_put_be32(&r.data[1],sim_x_stiff[id]); r.data[5]=0x6b;
        app_can_rx(&r,sim_ms);
    } else if (op==0x48 || op==0x4a || op==0x4b) {
        mc_frame_t r={0};
        r.id=(uint32_t)id<<8; r.dlc=3; r.data[0]=op; r.data[1]=2; r.data[2]=0x6b;
        app_can_rx(&r,sim_ms);
    }
}
bool platform_can_send_optional(const mc_frame_t *f) {
    if (handle_config_request(f)) return true;
    assert(running_lateral_jog() && !bus.waiting && !bus.step && !queued);
    assert(f->dlc==2 && f->data[1]==0x6b && (f->data[0]==0x24 || f->data[0]==0x27));
    assert(bus.cycle_ms!=last_load_cycle && sim_ms-bus.cycle_ms<=bus.c.period_ms-5u);
    last_load_cycle=bus.cycle_ms;
    ++load_requests;
    if (load_busy) return false;
    if (load_drop) return true;
    load_reply=*f; load_reply.dlc=4;
    unsigned value=f->data[0]==0x27 && (f->id>>8)==loaded_wheel ? 3900u : 2202u;
    load_reply.data[1]=(uint8_t)(value>>8);load_reply.data[2]=(uint8_t)value;load_reply.data[3]=0x6b;
    return true;
}
void platform_uart_log_optional(const char *s) {
    if (emit_score_sim && !strncmp(s,"ROWTRACE ",9)) fputs(s,stdout);
    if (!strncmp(s,"ROWTRACE ",9)) {
        unsigned long run,ms; int travel,yaw,peak,front,rear,cmd,vel; long af,ar; unsigned valid;
        assert(sscanf(s,"ROWTRACE run=%lu ms=%lu s=%d yaw100=%d peak100=%d gap=%d/%d age=%ld/%ld cmd=%d vel=%d valid=%u",
                      &run,&ms,&travel,&yaw,&peak,&front,&rear,&af,&ar,&cmd,&vel,&valid)==12);
        assert(run==trace_leg.run && run==patrol.run_id && ms==sim_ms && peak>=0 && valid<=31u);
        if (valid&2u) assert((valid&1u) && !(valid&24u) && af>=0 && ar>=0);
        if (valid&8u) assert((valid&1u) && af>=0);
        if (valid&16u) assert((valid&1u) && ar>=0);
        last_trace_valid=valid;last_trace_gaps[0]=front;last_trace_gaps[1]=rear;
        if (state!=RUN) {assert(cmd==0); ++training_stop_trace_count;}
        ++training_trace_count;
        return;
    }
    char units[16]; unsigned long run,start,req,ms; unsigned id,value; long raw,travel;
    assert(sscanf(s,"JOGLOAD run=%lu start_ms=%lu req_ms=%lu ms=%lu id=%u goal_raw=%ld s=%ld %15[^=]=%u",
                  &run,&start,&req,&ms,&id,&raw,&travel,units,&value)==9);
    assert(run==patrol.run_id && start==patrol.since && req==jog_load.sent_ms && ms==sim_ms);
    unsigned expected=!strcmp(units,"phase_mA") && id==loaded_wheel ? 3900u : 2202u;
    assert(running_lateral_jog() && id>=1 && id<=4 && raw!=0 && value==expected);
    assert(!strcmp(units,"phase_mA") || !strcmp(units,"bus_mV"));
    load_wheels[!strcmp(units,"bus_mV")] |= 1u << (id-1u);
    ++load_reports;
}
bool platform_can_send(void *unused,const mc_frame_t *f) {
    (void)unused;
    if (handle_config_request(f) || handle_fw_tune_request(f)) return true;
    unsigned id=f->id>>8,op=f->data[0];
    if ((op==0x24 || op==0x27 || op==0x3a || op==0x42 || op==0x1a) && power_read.id && bus.mode==BASE_OFF) {
        power_request=*f; ++power_requests; return true;
    }
    if (op==0xff) {
        memcpy(wheel,staged,sizeof wheel);
        if (audit_start_orders) for (unsigned i=0;i<4;++i)
            synced_order[i]=staged[bus.c.id[i]]*bus.c.sign[i];
        int raw_lim=fixture_rpm_limit*(int)(bus.c.wire_per_rpm?bus.c.wire_per_rpm:1u);
        for (unsigned id=1;id<=4;++id) {
            if (locked_wheel_mask & (1u<<id)) wheel[id]=0;
            else if (fixture_rpm_limit && abs(wheel[id])>raw_lim)
                wheel[id]=wheel[id]<0 ? -raw_lim : raw_lim;
            if (reversed_wheel_mask & (1u<<id)) wheel[id]=-wheel[id];
        }
        if (wheel[1] || wheel[2] || wheel[3] || wheel[4]) ++nonzero_syncs;
        return true;
    }
    assert(!queued && id>=1 && id<=4);
    queued=true; memset(&ack,0,sizeof ack);
    ack.id=f->id; ack.dlc=3; ack.data[0]=(uint8_t)op; ack.data[1]=2;
    switch(op) {
    case 0x1a:
        ack.data[1]=sim_fw_x[id] ? 0x04 : 0x06;
        break;
    case 0xd5:
        assert(f->dlc==5 && f->data[1]==0x69 && f->data[2]==0x01 && f->data[3]<=2u);
        sim_fw_x[id]=(f->data[3]==0u);
        if (f->data[3]==0u) sim_fw_turbo[id]=false;
        ++fw_switch_count;
        break;
    case 0xf3: break;
    case 0xf6:
        if (bus.c.x_firmware) {
            assert(f->dlc==8 && f->data[6]==1u);
            uint16_t accel=(uint16_t)((f->data[2]<<8)+f->data[3]);
            staged[id]=(f->data[1]?-1:1)*(int)((f->data[4]<<8)+f->data[5]);
            if (staged[id] && accel==(uint16_t)BASE_X_ACCEL_LAUNCH) launch_accel_mask|=(uint8_t)(1u<<id);
        } else {
            assert(f->dlc==7 && f->data[5]==1u);
            staged[id]=(f->data[1]?-1:1)*(int)((f->data[2]<<8)+f->data[3]);
            if (staged[id] && f->data[4]==(uint8_t)BASE_EMM_ACCEL_LAUNCH) launch_accel_mask|=(uint8_t)(1u<<id);
        }
        break;
    case 0xfe:
        ++stop_requests;
        if (reject_stop_mask & (1u<<id)) {ack.data[1]=0xe2; ++e2_replies;}
        else staged[id]=wheel[id]=0;
        break;
    case 0x36: {
        uint32_t count=(uint32_t)fabs(turns[id]*(double)base_pos_per_rev(&bus));
        ack.dlc=7; ack.data[1]=turns[id]<0;
        for (int i=0;i<4;++i) ack.data[5-i]=(uint8_t)(count>>(8*i));
        break;
    }
    case 0x35:
        if (withhold_speed&(1u<<id)) {queued=false;return true;}
        ack.dlc=5; ack.data[1]=wheel[id]<0; ack.data[2]=(uint8_t)(abs(wheel[id])>>8);
        ack.data[3]=(uint8_t)abs(wheel[id]); break;
    case 0x3a:
        ack.data[1]=(protected_mask&(1u<<id)) ? 0x0d : 1;
        if (inject_rr_start_flag && id==4 && wheel[id]!=0) {
            ack.data[1]=0x05; /* Actual ID4 reply at the start of a ridge pass. */
            inject_rr_start_flag=false;
        }
        break;
    case 0x24:
        ack.dlc=4; ack.data[1]=0x39; ack.data[2]=0x9e; break;
    default: assert(0);
    }
    if (op==0xf3 || op==0xf6 || op==0xfe) {
        uint8_t mode=sim_fw_x[id] && !sim_fw_turbo[id] ? sim_x_cfg[id][CFG_X_ACK_MODE] : sim_emm_ack_mode[id];
        if (!fw_control_ack_enabled(mode)) queued=false;
    }
    ack.data[ack.dlc-1]=0x6b; return true;
}
bool upper_pick_init(void) {return true;}
bool upper_pick_start(uint8_t m,uint16_t d,uint32_t t) {(void)m;(void)d;(void)t;assert(0);return false;}
bool upper_pick_start_row(uint8_t mark,uint16_t dmm,uint32_t now) {
    assert((mark==1 || mark==2) && dmm==1300 && patrol.resting);
    ++arm_calls; at_home=false; arm_done=now+850; return true;
}
bool upper_pick_start_row_at(uint8_t mark,uint16_t dmm,uint16_t deg,uint32_t now) {
    assert(deg==0);
    return upper_pick_start_row(mark,dmm,now);
}
bool upper_pick_start_rolling(uint8_t mark,uint16_t dmm,uint16_t deg,uint32_t now) {
    assert((mark==1 || mark==2) && dmm==1300 && deg==0);
    ++arm_calls; at_home=false; arm_done=now+850; return true;
}
bool upper_pick_clear_to_cruise(void) {return at_home;}
bool upper_pick_check_stowed(uint32_t t) {
    (void)t; ++stow_queries;
    if (fail_probe_once) { fail_probe_once=false; probe_no_ack=true; }
    return true;
}
bool upper_pick_rearm_stow(void) {
    if (arm_motion_fault) return false;
    probe_no_ack=false;
    return true;
}
bool upper_pick_inspect_stow(uint32_t t) {(void)t;++inspect_calls;return true;}
bool upper_pick_inspect_axis(uint8_t id,uint32_t t) {
    return id>=1 && id<=6 && upper_pick_inspect_stow(t);
}
void upper_pick_axis_report(char *out,size_t n) {snprintf(out,n,"result=TEST");}
void upper_pick_voltage_fault(uint8_t *id,uint16_t *mv) {*id=0; *mv=0;}
void upper_pick_stow_report(char *out,size_t n) {snprintf(out,n,"ID3 result=TEST");}
bool upper_pick_take_step(char *out,size_t n,uint32_t run,uint32_t token) {
    (void)out;(void)n;(void)run;(void)token;return false;
}
bool upper_pick_stowed(void) {return at_home;}
bool upper_pick_empty(void) {return empty_next;}
bool upper_pick_busy(void) {return arm_done!=0;}
bool upper_pick_fault(void) {return probe_no_ack || arm_motion_fault;}
void upper_pick_step(uint32_t now,bool stopped) {
    if (arm_done) {
        assert(stopped);
        if (now>=arm_done) { at_home=!park_fails; arm_done=0; }
    }
}
void upper_pick_abort(void) {arm_done=0;++upper_aborts;}
const char *upper_pick_phase(void) {return "TEST";}

bool pick_eth_net_peer(void) {return true;}
static VisionPacket right_state,last_brake;
static VisionPacket auto_pick_state;
static unsigned brake_packets;
bool pick_eth_net_send(const VisionPacket *p) {
    if(p->op==V_ROW_RECEIPT) receipt=*p;
    if(p->op==V_ROW_STATE_RIGHT_TRIGGER) {++right_states;right_state=*p;}
    if(p->op==V_ROW_JOG_STATE) auto_pick_state=*p;
    if(p->op==V_ROW_BRAKE_RIGHT) {
        const VisionPacket *state=patrol.auto_pick_jog ? &auto_pick_state : &right_state;
        assert(p->job==state->job && p->seq==state->seq && state->status==RW_SCOUT &&
               (patrol.auto_pick_jog ? state->age_ms&1u : !state->age_ms));
        last_brake=*p;++brake_packets;
    }
    return true;
}
void pick_eth_net_poll(uint32_t now,PickEthPacket f,void (*lost)(void)) {(void)now;(void)f;(void)lost;}
const char *pick_eth_mac_state(void) {return "TEST";}
void rows_laser_init(void) {}
void rows_laser_set_mask(uint8_t m) {laser_mask=m;}
void rows_laser_poll(uint32_t now) {(void)now;}
/* Clock the two simulated optical sensors independently of control ticks.
   In run 23345 the fitted line moved +446 mm in 2206 mm of right travel
   in encoder coordinates. Here the ridge is fixed and that displacement
   enters the chassis-ground transform, never the firmware estimate. */
static void capture_moving_ranges(void) {
    float v[4], rscale=bus.c.wire_per_rpm ? (float)bus.c.wire_per_rpm : 1.f;
    for (unsigned i=0;i<4;++i)
        v[i]=(wheel[bus.c.id[i]]/rscale)*bus.c.sign[i]*(3.14159265f*bus.nav.wheel_diameter/60.f);
    float forward=(v[0]+v[1]+v[2]+v[3])*.25f;
    float left=(-v[0]+v[1]+v[2]-v[3])*.25f;
    float rate=(-v[0]+v[1]-v[2]+v[3])*(.25f/bus.nav.k_mm)*57.29578f;
    rate+=turn_bias_at_500*fabsf(left)/500.f;
    fixture_yaw_rate=rate;
    ground_yaw+=.001f*rate; simulated_yaw=33.f+ground_yaw;
    float theta=.01745329f*ground_yaw,ca=cosf(theta),sa=sinf(theta);
    float dy=.001f*(sa*forward+ca*left);
    ground_right_mm-=dy;
    ground_x+=.001f*(ca*forward-sa*left)+lateral_slip_ratio*dy;
    for (unsigned face=NAV_FRONT;face<=NAV_REAR;++face) {
        if (inconsistent_range_rates) {
            if (sim_ms%120u) continue;
        } else if (sim_ms%60u!=(face==NAV_FRONT ? 0u : 30u)) continue;
        float offset=physical_midline_mm-ground_x;
        float ground_range=(200.f+(face==NAV_FRONT ? offset : -offset))/ca;
        /* Both ranges drift together; they remain usable clearance bounds
           but their slopes cannot measure chassis motion normal to the row. */
        if (inconsistent_range_rates) ground_range+=((sim_ms/120u)%2u ? 7.f : -7.f);
        captured_faces[face]=(NavRange){ground_range-bus.nav.sensor_offset[face],sim_ms,NAV_HIT};
    }
}
void rows_laser_snapshot(NavRange r[4]) {
    memset(r,0,4*sizeof *r);
    float offset=physical_midline_mm-bus.od.x_mm;
    if(range_on) {
        r[NAV_FRONT]=(NavRange){85.f+offset,sim_ms,NAV_HIT};
        r[NAV_REAR]=(NavRange){85.f-offset+rear_range_bias_mm,sim_ms-rear_range_age_ms,NAV_HIT};
        if (sample_moving_ranges) memcpy(r,captured_faces,sizeof captured_faces);
        if (custom_lasers) memcpy(r,custom_rays,sizeof custom_rays);
        if (alignment_fixture) {
            r[0].stamp_ms=sim_ms-104u;r[1].stamp_ms=sim_ms-2u;
            if (alignment_fixture==2) {r[0].stamp_ms=sim_ms-12u;r[1].stamp_ms=held_stamp;}
            if (alignment_fixture==3) r[0].mm=10.f;
            if (alignment_fixture==4) {r[0].stamp_ms=sim_ms-16u;r[1].mm+=90.f;}
        }
    }
}
uint8_t rows_laser_stopped_mask(void) {return 0;}
uint8_t rows_laser_bus_lines(void) {return 0;}
uint8_t rows_laser_weak_mask(void) {return 0;}
int rows_laser_raw_status(unsigned i) {(void)i;return 0;}
unsigned rows_laser_recoveries(unsigned i) {(void)i;return 0;}
void rows_laser_restart_channel(unsigned i) {(void)i;}
LaserProbe rows_laser_probe(bool restart) {LaserProbe p={0};(void)restart;return p;}
void platform_watch_gyro_rx(void) {}
void platform_ready_led(bool on) {(void)on;}
void platform_uart_write(const char *s) {
    if (!strncmp(s,"JOGTRACK ",9)) snprintf(traction_reply,sizeof traction_reply,"%s",s);
    if (emit_score_sim && (!strncmp(s,"ROWCAND ",8) || !strncmp(s,"ROWJOG ",7) ||
        !strncmp(s,"ROWPOSE ",8) || !strncmp(s,"ROWPROFILE ",11))) fputs(s,stdout);
    if (!strncmp(s,"ROWCAND ",8)) {
        unsigned long run; char direction[8]; int slip,trim100;
        assert(sscanf(s,"ROWCAND run=%lu dir=%7s slip_milli=%d trim100=%d",&run,direction,&slip,&trim100)==4);
        assert(run==patrol.run_id && !strcmp(direction,patrol.direction>0?"LEFT":"RIGHT"));
        assert(slip==jog_slip_milli[patrol.direction>0] && trim100==(int)lroundf(trim*100.f));
        ++training_candidate_count;
    }
    if (!strncmp(s,"ROWTRAIN ",9)) snprintf(train_reply,sizeof train_reply,"%s",s);
    if (!strncmp(s,"ROWLEARN ",9)) snprintf(learn_reply,sizeof learn_reply,"%s",s);
    if (!strncmp(s,"ROWCFG ",7) && strstr(s,"result=")) snprintf(config_result,sizeof config_result,"%s",s);
    if (!strncmp(s,"ROWTORQUE ",10)) {
        unsigned id;
        if (sscanf(s,"ROWTORQUE id=%u",&id)==1 && id>=1 && id<=4)
            snprintf(torque_result[id],sizeof torque_result[id],"%s",s);
        else snprintf(torque_summary,sizeof torque_summary,"%s",s);
    }
    if (!strncmp(s,"BASEWHEELS ",11)) snprintf(wheel_reply,sizeof wheel_reply,"%s",s);
    if (strstr(s," stall_guard=")) snprintf(guard_reply,sizeof guard_reply,"%s",s);
    if (!strncmp(s,"ROWPOWER ",9) && !strstr(s,"DONE")) snprintf(power_reply,sizeof power_reply,"%s",s);
    if (!strncmp(s,"ROWJOG ",7) || !strncmp(s,"ROWSCALE ",9)) snprintf(jog_reply,sizeof jog_reply,"%s",s);
    if (!strncmp(s,"ROWREMOTE ",10) || !strncmp(s,"ROW220 REFUSED",14))
        snprintf(remote_reply,sizeof remote_reply,"%s",s);
    if (!strncmp(s,"ROWLASER ",9)) snprintf(laser_reply,sizeof laser_reply,"%s",s);
    if (strstr(s,"missing_IMU=")) snprintf(key_feedback_line,sizeof key_feedback_line,"%s",s);
    if (strstr(s,"ROWLINE ")) snprintf(ridge_line,sizeof ridge_line,"%s",s);
    if (!strncmp(s,"ROWFWSYNC ",10)) snprintf(fw_sync_reply,sizeof fw_sync_reply,"%s",s);
    if (strstr(s,"ROW220 INSPECT ID3")) ++inspect_reports;
    if (strstr(s,"ROW220 FAULT") && strstr(s,"why=")) fault_logged=true;
    if (strstr(s,"why=ROW220 END POSITION") && strstr(s," s=") && strstr(s," target=2200")) bad_endpoint_logged=true;
    if (strstr(s,"ROWDRV t=") && strstr(s,"wheelGoal=") && strstr(s,"rpm=")) open_drive_logged=true;
}
uint32_t platform_row_nonce(void) {return ++nonce;}
bool platform_progress_load(uint32_t *p) {(void)p;return false;}
bool platform_lateral_scale_load(uint32_t *p) {*p=saved_scale;return saved_scale!=0;}
bool platform_jog_learning_load(uint32_t *p) {*p=saved_learning;return saved_learning!=0;}
bool platform_progress_save(uint32_t p) {
    if ((p>>27)==0x16u) saved_scale=p;
    if ((p>>27)==0x17u) {saved_learning=p;++learning_writes;}
    return true;
}
void platform_read_gyro_stats(GyroRxStats *p,bool clear) {(void)clear;memset(p,0,sizeof *p);}
static uint32_t imu_port_baud,imu_device_baud;
static unsigned imu_baud_writes,imu_saves;
static bool imu_wired,imu_unlocked,imu_reject_baud,imu_drop_save;
static uint16_t imu_rate_code=6,imu_max_rate_code;
void platform_gyro_select_baud(uint32_t baud) {imu_port_baud=baud;}
unsigned platform_gyro_probe(void) {
    if (imu_device_baud!=imu_port_baud) return 0;
    return GYRO_HAVE_ANGLE|(imu_wired ? GYRO_HAVE_BAUD : 0);
}
bool platform_gyro_setting(uint8_t reg,uint16_t value) {
    assert(imu_wired && imu_port_baud==imu_device_baud);
    if (reg==0x69 && value==0xb588) {imu_unlocked=true;return true;}
    assert(imu_unlocked); imu_unlocked=false;
    if (reg==0x04 && value==7) {
        ++imu_baud_writes;
        if (!imu_reject_baud) imu_device_baud=GYRO_RUN_BAUD;
        return true;
    }
    if (reg==0x03) {imu_rate_code=value;return true;}
    assert(reg==0 && value==0 && imu_port_baud==GYRO_RUN_BAUD);
    ++imu_saves;
    if (imu_drop_save) imu_wired=false;
    return true;
}
bool platform_gyro_read_rate(uint16_t *code) {
    if (!imu_wired || imu_port_baud!=imu_device_baud) return false;
    *code=imu_rate_code;return true;
}
void platform_gyro_measure(unsigned *angle_hz,unsigned *gyro_hz) {
    unsigned hz=10;
    if (imu_rate_code>=11 && imu_rate_code<=imu_max_rate_code)
        hz=imu_rate_code==13 ? 1000 : imu_rate_code==12 ? 500 : 200;
    *angle_hz=*gyro_hz=hz;
}
bool arms_clear_to_drive(const arms_t *a) {(void)a;return true;}
void arms_abort(arms_t *a,uint32_t now) {(void)a;(void)now;}
uint8_t mission_submit_pc_pick(void *m,const VisionPacket *p,uint32_t now) {(void)m;(void)p;(void)now;return 0;}

static void advance(unsigned ms) {
    while (ms--) {
        ++sim_ms;
        if (audit_start_orders) for (unsigned i=0;i<4;++i)
            expected_area[i][synced_order[i]<0]+=(unsigned)abs(synced_order[i]);
        double escale=bus.c.wire_per_rpm ? (double)bus.c.wire_per_rpm : 1.0;
        for (int i=1;i<=4;++i) turns[i]+=wheel[i]/(60000.*escale);
        if (sample_moving_ranges) capture_moving_ranges();
        if (imu_on) {imu.sample.yaw_valid=true; imu.sample.yaw_deg=simulated_yaw; imu.sample.yaw_ms=sim_ms;}
        if (imu_on && feed_rate && sim_ms%10u==0u) {
            imu.sample.gyro_valid=true; imu.sample.gyro_z_dps=fixture_yaw_rate;
            imu.sample.gyro_ms=sim_ms; ++imu.sample.gyro_seq;
        }
        if(queued) {
            queued=false;app_can_rx(&ack,sim_ms);
            if (audit_start_orders && bus.track_start_orders && ack.data[0]==0x36u) {
                unsigned i=0;
                while (i<4 && bus.c.id[i]!=(ack.id>>8)) ++i;
                assert(i<4 && bus.position_order[i].ms==sim_ms);
                assert(!memcmp(bus.position_order[i].area,expected_area[i],sizeof expected_area[i]));
                ++audited_replies;
            }
        }
        if (config_response) deliver_config_response();
        if (tune_reply_op) deliver_tune_response();
        if (load_reply.dlc) {
            mc_frame_t other=load_reply;
            other.id=(((load_reply.id>>8)%4u)+1u)<<8;
            assert(!jog_load_receive(&other,sim_ms));
            assert(!jog_load_receive(&load_reply,jog_load.sent_ms+jog_load.window_ms));
            app_can_rx(&load_reply,sim_ms);load_reply.dlc=0;
        }
        app_course_tick(sim_ms,sim_keys);
    }
}
static void command(const char *s) {
    while (*s) app_console_byte((uint8_t)*s++,sim_ms);
    app_console_byte('\r',sim_ms);
}
static RowReply request(uint8_t op,unsigned id,int stop,uint8_t mark) {
    VisionPacket p={0}; p.op=op; p.job=patrol.run_id; p.seq=id; p.xyz[0]=(int16_t)stop;
    if (op==V_ROW_PLAN) { p.xyz[1]=(int16_t)lroundf(patrol.s); p.xyz[2]=(int16_t)(stop-p.xyz[1]); }
    if (mark) {p.claw[0]=mark; p.claw[1]=1300;}
    eth_packet(&p,sim_ms,sim_ms); return (RowReply)receipt.status;
}
static void observation(uint32_t job,uint32_t frame_ms,uint16_t age,int16_t extra) {
    VisionPacket p={0},decoded={0},before=receipt;
    VisionParser parser={0}; uint8_t wire[WIRE_SIZE];
    p.op=V_ROW_OBSERVE_RIGHT; p.job=job; p.seq=frame_ms; p.age_ms=age; p.xyz[0]=extra;
    wire_encode(wire,&p);
    for (unsigned i=0;i<WIRE_SIZE;++i) assert(wire_feed(&parser,wire[i],&decoded)==(i+1u==WIRE_SIZE));
    eth_packet(&decoded,sim_ms,sim_ms);
    assert(!memcmp(&before,&receipt,sizeof receipt));
}
static void clear_view(uint32_t frame_ms) {
    VisionPacket p={0},decoded={0}; uint8_t wire[WIRE_SIZE]; VisionParser parser={0};
    p.op=V_ROW_CLEAR_RIGHT;p.job=patrol.run_id;p.seq=frame_ms;
    wire_encode(wire,&p);
    for (unsigned i=0;i<WIRE_SIZE;++i) assert(wire_feed(&parser,wire[i],&decoded)==(i+1u==WIRE_SIZE));
    eth_packet(&decoded,sim_ms,sim_ms);
}
static void await_s(float mm) {
    for (int i=0;i<1000 && patrol.s<mm && state==RUN;++i) advance(40);
    assert(state==RUN && patrol.s>=mm);
}
static void start_pass(bool left) {
    unsigned initial=nonzero_syncs;
    advance(120); command(left?"row220 left":"row220 right"); advance(100);
    assert(patrol.phase==RW_WAIT && bus.mode==BASE_OFF && nonzero_syncs==initial);
    assert(request(V_ROW_READY,0,0,0)==RW_ACCEPTED);
    advance(150); assert(patrol.phase==RW_SCOUT);
    assert(patrol.direction==(left?1:-1));
}
static void ridge_tuning(void) {
    imu_device_baud=GYRO_FACTORY_BAUD;
    assert(strstr(configure_imu_230400(),"NO BAUD REPLY") && imu_port_baud==GYRO_RUN_BAUD && !imu_baud_writes);
    imu_wired=imu_reject_baud=true;
    assert(strstr(configure_imu_230400(),"UNVERIFIED") && imu_baud_writes==1 && !imu_saves);
    imu_reject_baud=false;
    assert(strstr(configure_imu_230400(),"verified=1") && imu_baud_writes==2 && imu_saves==1);
    imu_drop_save=true;
    assert(strstr(configure_imu_230400(),"POST-SAVE") && imu_baud_writes==2 && imu_saves==2);
    assert(strstr(configure_imu_230400(),"UNVERIFIED") && imu_saves==2);
    RowPatrol row;
    row_patrol_init(&row,1,1);
    assert(fabsf(row_ridge_scout_ceiling(&row,ROW_PATROL_CLEAR_MM_S,.1f)-168.f)<.01f);
    for (unsigned i=0;i<9;++i) row_ridge_scout_ceiling(&row,ROW_PATROL_CLEAR_MM_S,.1f);
    assert(row.scout_speed_ceiling==ROW_PATROL_CLEAR_MM_S);
    assert(row_ridge_scout_ceiling(&row,ROW_SCOUT_MM_S,.01f)==ROW_SCOUT_MM_S);
    assert(row_ridge_scout_ceiling(&row,70.f,.01f)==70.f);
    assert(fabsf(row_ridge_scout_ceiling(&row,260.f,.1f)-88.f)<.01f);

    for (int direction=-1;direction<=1;direction+=2) {
        row_patrol_init(&row,direction,1);
        row.have_line=true;
        row.ridge_limit=ROW_CLEAR_CRUISE_MM_S;
        for (unsigned i=0;i<300;++i) row_lateral_2200_speed(&row,2200.f,0.f,1.f,true,.01f);
        assert(fabsf(row.command-(direction<0 ? 300.f : 340.f))<.01f);
        row.command=row.jog_start_s=0.f;
        for (unsigned i=0;i<300;++i) row_jog_speed(&row,2200.f,0.f,0.f,.01f);
        assert(fabsf(row.command-(direction<0 ? 300.f : 340.f))<.01f);
    }

    app_init();
    range_on=false; at_home=true;
    unsigned moves=nonzero_syncs;
    start_pass(true);
    advance(ROW220_RIDGE_WAIT_MS+600u);
    assert(state==STOPPED && patrol.phase==RW_FAULT && nonzero_syncs==moves);
    assert(!strcmp(reason,"ROW220 RIDGE COVERAGE") && patrol.s<4.f);

    start_pass(true);
    moves=nonzero_syncs;
    advance(1000);
    assert(state==RUN && !strcmp(reason,"ROW220 WAIT RIDGES") && nonzero_syncs==moves);
    range_on=true;
    await_s(100.f);
    assert(!patrol.ridge_wait_since);
    await_s(2196.f);
    advance(240);
    assert(state==RUN && patrol.s>=2196.f && patrol.s<=2212.f);
    range_on=false; patrol.have_line=false;
    moves=nonzero_syncs;
    advance(ROW220_END_HOLD_MS+600u);
    assert(state==DONE && patrol.phase==RW_DONE && nonzero_syncs==moves);
    assert(!strcmp(reason,"ROW220 END"));
    range_on=true;

    locked_wheel_mask=0x1eu;
    start_pass(false);
    advance(1800);
    assert(patrol.phase==RW_SCOUT && patrol.s==0.f && fabsf(row_left_command+90.f)<.1f);
    locked_wheel_mask=0;
    /* The fake motor only copies its target on CAN sync. Apply the held target
       when the fixture releases the wheels, as a real drive continues to do. */
    memcpy(wheel,staged,sizeof wheel);
    await_s(150.f);
    assert(patrol.command>90.f && row_forward_command==0.f);
    command("stop");
    advance(400);
    assert(state==STOPPED && bus.stop_confirmed);

    locked_wheel_mask=0x1eu;
    command("row220 jog right 2400 rearover 10");
    advance(1600);
    assert(state==RUN && mission==BASE_JOG && patrol.have_line && patrol.s==0.f);
    assert(patrol.jog_cold_start && fabsf(patrol.command-(float)ROW_MANUAL_JOG_LAUNCH_MM_S)<.1f);
    locked_wheel_mask=0;
    memcpy(wheel,staged,sizeof wheel);
    await_s(150.f);
    assert(patrol.command>(float)ROW_MANUAL_JOG_LAUNCH_MM_S);
    command("stop");
    advance(400);
    assert(state==STOPPED && bus.stop_confirmed);

    for (int dir=-1;dir<=1;dir+=2) {
        physical_midline_mm=dir*10.f;
        command(dir<0 ? "row220 jog right 2400 rearover 10" : "row220 jog left 2400 rearover 10");
        assert(state==RUN && !patrol.jog_rolling_profile && patrol.have_line);
        await_s(160.f);
        float min_v=650.f;
        /* Move the simulated row center back and forth across our heading.
           Clear, offset faces must not turn into a pulsing speed or normal order. */
        while (state==RUN && patrol.s<1800.f && sim_ms-patrol.since<18000u) {
            physical_midline_mm=patrol.s<650.f ? 10.f : -10.f;
            advance(10);
            assert(row_forward_command==0.f);
            if (patrol.s>650.f) min_v=fminf(min_v,patrol.command);
        }
        assert(patrol.s>=1800.f && min_v>(dir<0 ? 299.f : 339.f));
        advance(8000);
        assert(state==DONE && bus.stop_confirmed && fabsf(2400.f-patrol.s)<=6.f);
        advance(300);
    }
    physical_midline_mm=0.f;
    command("row220 jog left 2400 rearover 10");
    await_s(100.f);
    alignment_fixture=1; /* newest pair is 102 ms apart */
    advance(300);
    assert(state==RUN && patrol.ridge_limit>ROW_SCOUT_MM_S);
    alignment_fixture=0;
    range_on=false;
    advance(800);
    /* Once moving, heading_jog stays in motion under gyro lock instead of stopping on laser loss. */
    assert(state==RUN && patrol.command>0.f && patrol.command<=ROW_SCOUT_MM_S+1.f);
    range_on=true;
    advance(400);
    assert(state==RUN && patrol.command>0.f);
    physical_midline_mm=45.f; /* rear closes while front opens */
    advance(400);
    assert(state==RUN && patrol.recenter_dir==1 && row_forward_command>0.f && row_left_command>0.f);
    physical_midline_mm=-45.f;
    advance(450);
    assert(state==RUN && patrol.recenter_dir==-1 && row_forward_command<0.f && row_left_command>0.f);
    command("stop"); advance(400); physical_midline_mm=0.f;

    row_patrol_init(&row,-1,1);
    row.jog_recenter=true;
    row.rear_reserve_mm=10.f;
    NavRange replay[4]={{67.f,0,NAV_HIT},{74.f,0,NAV_HIT}};
    for (unsigned sample=1;sample<=22;++sample) {
        unsigned now=sample*70u;
        replay[0].stamp_ms=replay[1].stamp_ms=now;
        bool near=sample==5 || (sample>=10 && sample<18);
        replay[0].mm=near ? 112.f:67.f;
        replay[1].mm=near ? 25.f:74.f;
        for (unsigned tick=0;tick<7;++tick)
            assert(row_ridge_recenter(&row,&bus.nav,replay,now+tick*10u,0.f,0.f,.01f));
        if (sample<12) assert(row.recenter_dir==0);
        if (sample==12) assert(row.recenter_dir==1);
        if (sample==16) assert(row.recenter_dir==1 && row.recenter_angle>0.f && row.recenter_fraction>=.599f);
    }
    assert(row.recenter_dir==0);
    row_patrol_init(&row,1,1);
    for (unsigned k=1;k<=5;++k) {
        uint32_t ts=50u+k*50u;
        NavRange wall_hit[4]={{3.f,ts,NAV_HIT},{120.f,ts,NAV_HIT}};
        assert(row_ridge_recenter(&row,&bus.nav,wall_hit,ts,0.f,0.f,.01f));
    }
    assert(row.recenter_dir==-1 && row.recenter_target<-12.f);
    NavRange wall_blind[4]={{0.f,0,NAV_UNKNOWN},{120.f,350,NAV_HIT}};
    assert(row_ridge_recenter(&row,&bus.nav,wall_blind,350,0.f,0.f,.01f));
    assert(row.recenter_dir==-1 && row.recenter_target<-12.f);

    imu_wired=true; imu_drop_save=false; imu_device_baud=GYRO_FACTORY_BAUD;
    advance(300);
    command("imu baud 230400");
    assert(imu_device_baud==GYRO_RUN_BAUD && imu_saves==3);
    command("imu rate max");
    assert(imu_rate_code==6 && imu_saves==3);
    imu_max_rate_code=12;
    command("imu rate max");
    assert(imu_rate_code==12 && imu_saves==4);
    imu_max_rate_code=13;
    command("imu rate max");
    assert(imu_rate_code==13 && imu_saves==5);

    row_patrol_init(&row,1,1);
    row.have_line=true;
    row.s=100.f; row.velocity=160.f;
    row.ridge_limit=ROW_CLEAR_CRUISE_MM_S;
    for (unsigned t=0;t<300;++t) row_heading_jog_speed(&row,2000.f,0.f,94.f,.01f);
    assert(fabsf(row.command-254.f)<.01f);
    row.velocity=0.f;
    float previous=row.command;
    row_heading_jog_speed(&row,2000.f,0.f,94.f,.01f);
    assert(row.command<previous && previous-row.command<=3.51f);
    row.s=130.f;
    for (unsigned t=0;t<100;++t) row_heading_jog_speed(&row,2000.f,0.f,94.f,.01f);
    assert(row.command>94.f && row.command<105.f);
    row_patrol_init(&row,-1,1);
    row.have_line=true; row.ridge_limit=ROW_CLEAR_CRUISE_MM_S;
    for (unsigned t=0;t<35;++t) row_heading_jog_speed(&row,2200.f,0.f,102.f,.01f);
    assert(row.command>=65.f && row.command<=115.f);
    row.s=50.f; row.velocity=120.f;
    for (unsigned t=0;t<150;++t) row_heading_jog_speed(&row,2200.f,0.f,102.f,.01f);
    assert(row.command>200.f);
    row.velocity=0.f;
    for (unsigned t=0;t<10;++t) row_heading_jog_speed(&row,2200.f,0.f,102.f,.01f);
    assert(row.command>180.f);
    for (unsigned t=0;t<100;++t) row_heading_speed(&row,2200.f,5.5f,200.f,.01f);
    assert(row.command<5.f);
    for (unsigned t=0;t<100;++t) row_heading_speed(&row,2200.f,3.5f,200.f,.01f);
    assert(row.command>60.f);
    row_turn=0.f; trim=0.f;
    assert(fabsf(course_heading_turn(3.0f,-15.0f,.02f,true,false))<2.0f);
    row_patrol_init(&row,-1,1);
    row.have_line=true; row.s=50.f; row.velocity=0.f; row.ridge_limit=ROW_CLEAR_CRUISE_MM_S;
    for (unsigned t=0;t<60;++t) row_heading_jog_speed(&row,2200.f,-8.0f,102.f,.01f);
    assert(row.command<10.f);

    reset_wheel_smoother();
    jog_tracking.launch_released=true;
    memset(&bus,0,sizeof bus);
    bus.speed_mask=15u;
    bus.c.fresh_ms=200u;
    bus.stop[3].flags_valid=true;
    bus.stop[3].flags=5u;
    bus.stop[3].flags_ms=100u;
    float prev_guard[4]={0};
    for (unsigned step_i=0;step_i<25u;++step_i) {
        float g_rpm[4]={45.f,-45.f,-45.f,45.f};
        apply_lateral_wheel_guard(g_rpm,-1,.02f,120u);
        for (unsigned w=0;w<4u;++w) {
            assert(fabsf(g_rpm[w]-prev_guard[w])<=240.f*0.02f+0.05f);
            prev_guard[w]=g_rpm[w];
        }
    }
    assert(fabsf(prev_guard[3])>=44.5f);

    reset_wheel_smoother();
    bus.stop[3].flags=1u;
    bus.speed_rpm[0]=5.f; bus.speed_rpm[1]=-5.f; bus.speed_rpm[2]=-5.f; bus.speed_rpm[3]=5.f;
    memset(prev_guard,0,sizeof prev_guard);
    float first_step_mag=0.f;
    for (unsigned step_i=0;step_i<25u;++step_i) {
        float g_rpm[4]={45.f,-45.f,-45.f,45.f};
        apply_lateral_wheel_guard(g_rpm,-1,.02f,120u);
        if (step_i==0u) first_step_mag=fabsf(g_rpm[0]);
        for (unsigned w=0;w<4u;++w) prev_guard[w]=g_rpm[w];
    }
    /* Jerk-limited S-curve starts gently (< full 240*0.02 = 4.8 RPM step) yet reaches 45 RPM in 0.5 s. */
    assert(first_step_mag<2.0f && fabsf(prev_guard[3])>=44.5f);

    /* Cross-coupled 4-wheel sync: lagging wheel 0 gets boosted while leading wheels trim symmetrically. */
    reset_wheel_smoother();
    bus.speed_rpm[0]=10.f; bus.speed_rpm[1]=-35.f; bus.speed_rpm[2]=-35.f; bus.speed_rpm[3]=35.f;
    for (unsigned step_i=0;step_i<35u;++step_i) {
        float s_rpm[4]={40.f,-40.f,-40.f,40.f};
        apply_lateral_wheel_guard(s_rpm,-1,.02f,120u);
        if (step_i==34u) {
            assert(s_rpm[0]>wheel_cmd_rpm[0]+1.0f && s_rpm[1]>wheel_cmd_rpm[1]);
            assert(fabsf(wheel_sync_trim[0]+wheel_sync_trim[1]+wheel_sync_trim[2]+wheel_sync_trim[3])<.01f);
        }
    }

    /* 0.4 RPM command hysteresis deadband holds tiny jitter and passes >= 0.4 RPM updates. */
    bus.speed_rpm[0]=40.f; bus.speed_rpm[1]=-40.f; bus.speed_rpm[2]=-40.f; bus.speed_rpm[3]=40.f;
    for (unsigned step_i=0;step_i<15u;++step_i) {
        float settle[4]={40.f,-40.f,-40.f,40.f};
        apply_lateral_wheel_guard(settle,-1,.02f,120u);
    }
    float held[4]={40.2f,-40.2f,-40.2f,40.2f};
    apply_lateral_wheel_guard(held,-1,.02f,120u);
    for (unsigned w=0;w<4u;++w) assert(fabsf(held[w]-wheel_sent_rpm[w])<1e-4f);
    float moved[4]={41.5f,-41.5f,-41.5f,41.5f};
    apply_lateral_wheel_guard(moved,-1,.02f,120u);
    assert(fabsf(moved[0])>40.6f);
    reset_wheel_smoother();

    wit_imu_t sensor;
    wit_imu_init(&sensor);
    for (unsigned t=1;t<=1300u;++t) {
        int value=1600+(t%2u ? 600 : -600);
        uint8_t frame[11]={0x55,0x52,0,0,0,0,(uint8_t)value,(uint8_t)(value>>8)};
        for (unsigned i=0;i<10;++i) frame[10]+=frame[i];
        for (unsigned i=0;i<11;++i) wit_imu_feed(&sensor,frame[i],t);
        if (t>1100u) assert(fabsf(sensor.sample.gyro_z_dps-1600.f*2000.f/32768.f)<.02f);
    }
    assert(sensor.gyro_hz==1000u && sensor.sample.gyro_seq==1300u && sensor.filter_active==1u);
    wit_imu_init(&sensor);
    for (unsigned t=2;t<=2600u;t+=2u) {
        int value=1600+((t/2u)%2u ? 600 : -600);
        uint8_t frame[11]={0x55,0x52,0,0,0,0,(uint8_t)value,(uint8_t)(value>>8)};
        for (unsigned i=0;i<10;++i) frame[10]+=frame[i];
        for (unsigned i=0;i<11;++i) wit_imu_feed(&sensor,frame[i],t);
        if (t>2200u) assert(fabsf(sensor.sample.gyro_z_dps-1600.f*2000.f/32768.f)<.05f);
    }
    assert(sensor.gyro_hz==500u && sensor.sample.gyro_seq==1300u && sensor.filter_active==2u);
}
static void pick(unsigned id,int stop,bool empty) {
    unsigned initial=arm_calls;
    bool observed=row_observing(sim_ms);
    assert(request(V_ROW_PLAN,id,stop,0)==RW_ACCEPTED);
    assert(observed==patrol.approach_observed);
    for (int i=0;i<500 && patrol.phase==RW_APPROACH;++i) {
        advance(40);
        if (observed) assert(arc.row.speed<=ROW_SCOUT_MM_S+.5f);
    }
    assert(patrol.phase==RW_STATION && patrol.resting && fabsf(patrol.s-stop)<=6.f);
    assert(fabsf(bus.od.x_mm-(patrol.open_field ? patrol.line_x : 0.f))<=5.f);
    advance(60); empty_next=empty;
    assert(request(V_ROW_PICK,id,0,empty?2:1)==RW_ACCEPTED);
    float station=patrol.s;
    advance(600); assert(patrol.phase==RW_PICKING && fabsf(patrol.s-station)<.5f);
    advance(300); assert(arm_calls==initial+1);
    if (park_fails) {
        assert(patrol.phase==RW_FAULT && !at_home);
        assert(request(V_ROW_QUERY,id,0,0)==RW_HARD_FAULT);
    } else {
        assert(patrol.phase==RW_SCOUT && at_home && patrol.s>=station-.5f);
        assert(request(V_ROW_QUERY,id,0,0)==(empty?RW_EMPTY:RW_SUCCESS));
    }
}
static void all_keys(void) {
    unsigned syncs=nonzero_syncs;
    assert(!row_open_selected);
    sim_keys=1; advance(150);
    assert(state==READY && !right_states); /* Held at boot. */
    sim_keys=0; advance(100);
    command("row220 inspect"); advance(30);
    assert(inspect_calls==1 && inspect_reports && state==READY);
    sim_keys=4; advance(8); sim_keys=0; advance(80); assert(state==READY);
    for (unsigned bit=0;bit<4;bit++) {
        sim_keys=(uint8_t)(1u<<bit); advance(120);
        assert(patrol.phase==RW_WAIT && patrol.direction==-1 && state==RUN && !patrol.open_field);
        assert(laser_mask==((1u<<NAV_FRONT)|(1u<<NAV_REAR)));
        uint32_t run=patrol.run_id;
        assert(request(V_ROW_READY,0,0,0)==RW_NOT_READY);
        assert(request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED);
        sim_keys|=(uint8_t)(1u<<((bit+1)%4)); advance(50);
        sim_keys=(uint8_t)(1u<<((bit+1)%4)); advance(100);
        sim_keys=0; advance(8); sim_keys=15; advance(65);
        assert(patrol.phase==RW_WAIT && run==patrol.run_id && nonzero_syncs==syncs);
        sim_keys=0;
        if (bit==0) {
            range_on=false; advance(350);
            assert(!strcmp(reason,"ROW220 WAIT RIDGES") && nonzero_syncs==syncs);
            command("row220 drive");
            assert(strstr(ridge_line,"F/B=-1/-1") && strstr(ridge_line,"haveLine=0"));
            bus.od_fresh=false; bus.pos_mask=0;
            tick_row220(sim_ms,.01f);
            assert(!strcmp(reason,"ROW220 WAIT ODOM"));
            range_on=true;
        }
        advance(180); assert(patrol.phase==RW_SCOUT);
        if (bit==0) {
            command("row220 drive");assert(strstr(ridge_line,"haveLine=1"));
        }
        command("row220 inspect"); assert(inspect_calls==1);
        if (bit==3) {
            pick(1,700,false); await_s(2150); advance(5200);
            assert(patrol.phase==RW_DONE && state==DONE && fabsf(patrol.s-2200)<5);
        } else {
            await_s(90); sim_keys=(uint8_t)(1u<<((bit+2)%4)); advance(350);
            assert(patrol.phase==RW_FAULT && state==STOPPED && !strcmp(reason,"KEY STOP"));
            assert(fault_logged && !wheel[1] && !wheel[2] && !wheel[3] && !wheel[4]);
            advance(250); assert(patrol.run_id==run);
            sim_keys=0; advance(120);
        }
        syncs=nonzero_syncs;
    }
    sim_keys=15; advance(100); assert(state==RUN && patrol.phase==RW_WAIT);
    command("stop"); advance(320);
    assert(state==STOPPED && !trial.manual);
    assert(nonzero_syncs==syncs);
}
static void cancel_before_departure(void) {
    sim_keys=0; advance(160);
    unsigned stops=stop_requests,aborts=upper_aborts,rejected=e2_replies,moves=nonzero_syncs;
    reject_stop_mask=(1u<<2)|(1u<<3)|(1u<<4); /* These drives returned FE E2 6B in the field. */
    sim_keys=1; advance(100); sim_keys=0; advance(100);
    uint32_t first=patrol.run_id;
    assert(state==RUN && patrol.phase==RW_WAIT && bus.mode==BASE_OFF && !patrol.vision_ready);
    sim_keys=2; advance(100);
    assert(state==STOPPED && patrol.phase==RW_FAULT && !strcmp(reason,"KEY CANCEL WAIT"));
    assert(bus.mode==BASE_OFF && row_snapshot(sim_ms).run_id==first);
    assert(stop_requests==stops && upper_aborts==aborts && nonzero_syncs==moves);
    sim_keys=4; advance(180); assert(state==STOPPED && patrol.run_id==first);
    sim_keys=0; advance(100); sim_keys=8; advance(100);
    assert(state==RUN && patrol.phase==RW_WAIT && patrol.run_id!=first);
    assert(request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED);
    sim_keys=0; advance(180); await_s(60);
    sim_keys=1; advance(400);
    assert(state==STOPPING && !strcmp(reason,"KEY STOP") && bus.mode==BASE_STOPPING);
    assert(e2_replies>rejected && !bus.stop_confirmed && upper_aborts>aborts);
    reject_stop_mask=0; sim_keys=0; advance(320);
    assert(bus.stop_confirmed && state==STOPPED);

    sim_keys=8; advance(100); sim_keys=0; advance(100);
    assert(state==RUN && patrol.phase==RW_WAIT && bus.mode==BASE_OFF);
    /* An unverified wheel at the cancel edge still requires a real stop. */
    keys(sim_ms,2);
    bus.speed_ms[1]=sim_ms-bus.c.fresh_ms-1u;
    keys(sim_ms+25,2);
    assert(state==STOPPING && bus.mode==BASE_STOPPING && !strcmp(reason,"KEY STOP"));
    sim_keys=0; advance(320);
    assert(bus.stop_confirmed && state==STOPPED);
}
static void open_pass(void) {
    unsigned initial=nonzero_syncs;
    range_on=false;
    sim_keys=0; advance(200);
    command("row220 mode open");
    assert(row_open_selected && nonzero_syncs==initial && state!=RUN);
    app_init(); assert(!row_open_selected && state==READY);
    advance(200); command("row220 mode open"); assert(row_open_selected);
    command("row220 right"); advance(100);
    assert(!patrol.open_field && !row_right_trigger); /* Historical serial mission uses ridges. */
    assert(request(V_ROW_READY,0,0,0)==RW_ACCEPTED);
    advance(350); assert(!strcmp(reason,"ROW220 WAIT RIDGES") && nonzero_syncs==initial);
    command("stop"); advance(300);
    sim_keys=8; advance(120);
    assert(row_right_trigger && patrol.open_field && !laser_mask && patrol.direction==-1);
    sim_keys=0; advance(100); command("stop"); advance(300);
    command("row220 mode ridges"); assert(!row_open_selected);
    command("row220 start open right"); advance(120);
    assert(patrol.phase==RW_WAIT && row_right_trigger && patrol.open_field && !row_open_selected);
    observation(patrol.run_id,sim_ms,0,0); assert(!row_observing(sim_ms));
    simulated_yaw+=8.f; advance(100); /* Only departure heading counts after WAIT. */
    assert(request(V_ROW_READY,0,0,0)==RW_NOT_READY);
    assert(request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED);
    advance(200); await_s(90);
    assert(fabsf(yaw0-simulated_yaw)<.1f && fabsf(arc.row.slip+.018f)<.0001f);
    command("row220 mode open"); assert(!row_open_selected); /* Cannot switch during run. */
    simulated_yaw+=5.f; advance(80);
    int32_t turn= -bus.goal[NAV_FL]*bus.c.sign[NAV_FL]+bus.goal[NAV_FR]*bus.c.sign[NAV_FR]
                  -bus.goal[NAV_RL]*bus.c.sign[NAV_RL]+bus.goal[NAV_RR]*bus.c.sign[NAV_RR];
    assert(turn<0 && yaw_error<0); /* Positive yaw requires clockwise restoring motion. */
    assert(row_left_command < -50.f && fabsf(row_turn)<=8.1f); /* +5 degrees never cuts transverse speed. */
    simulated_yaw-=5.f;
    bus.od.x_mm+=25.f; advance(70);
    int32_t forward=0;
    for (unsigned i=0;i<4;++i) forward+=bus.goal[i]*bus.c.sign[i];
    assert(forward<0 && patrol.line_x<0.f && row_left_command < -50.f);
    await_s(700); assert(arc.row.speed>450.f && arc.row.speed<=row_tune.cruise+.5f);
    command("row220 drive"); assert(open_drive_logged);
    unsigned calls_at_speed=arm_calls;
    assert(request(V_ROW_PLAN,1,(int)patrol.s+8,0)==RW_NOT_READY && patrol.phase==RW_SCOUT && !patrol.target_id);
    advance(30); assert(row_left_command < -400.f && arm_calls==calls_at_speed);
    observation(patrol.run_id+1,sim_ms,0,0);
    observation(patrol.run_id,sim_ms-510,0,0);
    observation(patrol.run_id,sim_ms+10,0,0);
    observation(patrol.run_id,sim_ms,501,0);
    observation(patrol.run_id,sim_ms,0,1);
    assert(!row_observing(sim_ms) && patrol.phase==RW_SCOUT);
    uint32_t first=sim_ms;
    observation(patrol.run_id,first,0,0); advance(30);
    assert(row_observing(sim_ms) && arc.row.speed>400.f);
    observation(patrol.run_id,first-1u,0,0); assert(patrol.observation_ms==first);
    for (int i=0;i<8;++i) {
        observation(patrol.run_id,sim_ms,0,0); advance(170);
    }
    assert(row_observing(sim_ms) && arc.row.speed<110.f && patrol.phase==RW_SCOUT && arm_calls==calls_at_speed);
    int first_stop=(int)patrol.s+120;
    pick(1,first_stop,false); assert(!row_observing(sim_ms));
    pick(2,first_stop+420,true);
    await_s(2150); advance(5200);
    assert(patrol.phase==RW_DONE && state==DONE && patrol.direction==-1 && laser_mask==ALL_LASERS);
    assert(fabsf(patrol.s-2200.f)<5.f && fabsf(bus.od.y_mm+2200.f)<5.f && fabsf(bus.od.x_mm-patrol.line_x)<=5.f);

    command("row220 start open right"); advance(100);
    assert(request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED); advance(150);
    observation(patrol.run_id,sim_ms,0,0);
    assert(row_observing(sim_ms)); advance(940);
    assert(!row_observing(sim_ms) && patrol.phase==RW_SCOUT && !patrol.target_id);
    advance(1250); assert(arc.row.speed>400.f);
    int late_stop=(int)patrol.s+500;
    assert(request(V_ROW_PLAN,1,late_stop,0)==RW_ACCEPTED);
    unsigned before=arm_calls;
    bus.od.y_mm=-(late_stop+30.f); bus.od.x_mm=arc.row.slip*(late_stop+30.f);
    advance(1200);
    assert(state==RUN && patrol.phase==RW_SCOUT && !patrol.target_id && arm_calls==before);
    assert(request(V_ROW_QUERY,1,0,0)==RW_SKIPPED); /* An overrun never claims a pick. */
    bus.od.y_mm=-2260.f; bus.od.x_mm=arc.row.slip*2260.f;
    advance(3000);
    assert(state==STOPPED && patrol.phase==RW_FAULT && !strcmp(reason,"ROW220 END POSITION"));
    assert(bad_endpoint_logged);
    assert(!row_open_selected); /* A one-off open pass preserves the selected RIDGES mode. */
    app_init(); assert(!row_open_selected && state==READY);
}
static void retry_stow_with_key(void) {
    unsigned probes=stow_queries, moves=nonzero_syncs;
    sim_keys=0; advance(150);
    sim_keys=2; advance(120); sim_keys=0; advance(150);
    assert(!patrol.open_field && patrol.phase==RW_WAIT && state==RUN);
    fail_probe_once=true;
    assert(request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED);
    advance(700);
    assert(state==STOPPED && probe_no_ack && stow_queries==probes+1 && nonzero_syncs==moves);
    arm_motion_fault=true;
    sim_keys=4; advance(100); sim_keys=0; advance(140);
    assert(state==STOPPED && probe_no_ack && arm_motion_fault && stow_queries==probes+1);
    arm_motion_fault=false;
    sim_keys=8; advance(120); sim_keys=0; advance(150);
    assert(state==RUN && patrol.phase==RW_WAIT && !probe_no_ack && stow_queries==probes+1);
    assert(request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED);
    advance(250); assert(patrol.phase==RW_SCOUT && stow_queries==probes+2);
}
static void motion_frame(uint8_t kind,float value,float scale,uint32_t when) {
    int16_t raw=(int16_t)lroundf(value*32768.f/scale);
    uint8_t bytes[11]={0x55,kind};
    bytes[6]=(uint8_t)raw; bytes[7]=(uint8_t)((uint16_t)raw>>8);
    for (int i=0;i<10;++i) bytes[10]=(uint8_t)(bytes[10]+bytes[i]);
    for (int i=0;i<11;++i) app_imu_byte(bytes[i],when);
}
static void open_heading_rate(void) {
    /* Rotation seen on the ground but not reproduced by the slipping wheels.
       Relative heading crosses the +/-180 degree boundary between frames. */
    uint32_t now=2000;
    mission=ROW220; patrol.open_field=true; bus.mode=BASE_CYCLE; bus.pos_mask=0;
    yaw0=179.f; have_yaw=true; wit_imu_init(&imu);
    memset(&heading,0,sizeof heading);
    heading.wheel_reference=true; heading.wheel_ms=now; heading.wheel_rate=-12.f;
    motion_frame(0x53,179.f,180.f,now-140);
    motion_frame(0x53,-179.f,180.f,now-40);
    float yaw=0,rate=0;
    assert(drive_heading(now,.01f,&yaw,&rate));
    assert(fabsf(yaw-2.8f)<.02f && rate>0.f);
    /* Re-reading the same UART frame in a faster control tick cannot
       differentiate again or substitute a wheel turn in the opposite sign. */
    assert(drive_heading(now+10,.01f,&yaw,&rate));
    assert(fabsf(yaw-3.f)<.02f && fabsf(sampled_yaw_rate-20.f)<.1f && rate>0.f);
    motion_frame(0x52,-10.f,2000.f,now+10);
    heading.rate=0.f;
    assert(drive_heading(now+10,.01f,&yaw,&rate));
    assert(fabsf(yaw-1.5f)<.03f && rate<0.f); /* Fresh gyro takes priority. */
    heading.wheel_ms=now+170; heading.rate=0;
    assert(drive_heading(now+170,.01f,&yaw,&rate) && rate<0.f); /* Both rate sources expired. */
    motion_frame(0x53,178.f,180.f,now+240); /* Long interval breaks the angle pair. */
    assert(!have_yaw_rate);
    motion_frame(0x53,-179.f,180.f,now+240); /* Duplicate receive timestamp. */
    assert(!have_yaw_rate);
    motion_frame(0x53,179.f,180.f,now+340);
    assert(have_yaw_rate && fabsf(sampled_yaw_rate+20.f)<.1f);
}
static void cold_boot(uint8_t blocked,bool gyro) {
    queued=false; sim_keys=0; withhold_speed=blocked; imu_on=gyro;
    /* The simulated power cycle clears the UART-derived rate until two
       serial yaw frames have actually been supplied for this boot. */
    have_yaw_rate=false;
    memset(wheel,0,sizeof wheel); memset(staged,0,sizeof staged);
    app_init(); advance(120);
}
static void cold_first_key(void) {
    cold_boot(1u<<4,false);
    unsigned starts=nonce, moves=nonzero_syncs;
    sim_keys=1; advance(60); sim_keys=0; advance(100);
    assert(first_feedback_pending && state==READY && nonce==starts);
    command("row220 status");assert(strstr(key_feedback_line,"WAIT FIRST FEEDBACK"));
    imu_on=true; advance(90); assert(first_feedback_pending);
    withhold_speed=0; advance(180);
    assert(!first_feedback_pending && state==RUN && patrol.phase==RW_WAIT && nonce==starts+1);
    assert(nonzero_syncs==moves && row_right_trigger && !patrol.open_field);

    cold_boot(0x1e,false); starts=nonce;
    sim_keys=2; advance(80); sim_keys=0; advance(1480);
    assert(!first_feedback_pending && state==READY && strstr(key_feedback_line,"FIRST FEEDBACK TIMEOUT"));
    assert(strstr(key_feedback_line,"missing_IMU=1 missing_FL_FR_RL_RR=1/1/1/1"));
    imu_on=true; withhold_speed=0; advance(300); assert(nonce==starts && state==READY);

    cold_boot(0,false);
    sim_keys=4; advance(60); sim_keys=0; advance(90); assert(first_feedback_pending);
    sim_keys=1; advance(50); assert(!first_feedback_pending && strstr(key_feedback_line,"CANCEL FIRST FEEDBACK"));
    imu_on=true; sim_keys=0; advance(300); assert(nonce==starts && state==READY);

    cold_boot(0,false);
    sim_keys=2; advance(60); sim_keys=0; advance(60); command("stop");
    imu_on=true; advance(300); assert(!first_feedback_pending && nonce==starts && state==READY);
    cold_boot(0,false); wheel[1]=15; advance(80);
    sim_keys=4; advance(60); assert(!first_feedback_pending && nonce==starts && state==READY);
    cold_boot(0,false);
    sim_keys=1; advance(60); assert(first_feedback_pending);
    wheel[1]=15; advance(100); assert(!first_feedback_pending && nonce==starts && state==READY);
    imu_on=true; wheel[1]=0; sim_keys=0; advance(400); assert(nonce==starts);
    cold_boot(0,false); bus.fault=true;
    sim_keys=8; advance(50); assert(!first_feedback_pending && state==READY && nonce==starts);
    cold_boot(0,false); manual.request=true;
    sim_keys=1; advance(50); assert(!first_feedback_pending && state==READY && nonce==starts);
    manual.request=false;
}
static void measured_ridge_handoff(void) {
    NavConfig cfg={.sensor_offset={125,125,0,0},.body_length=250,.body_width=310,.margin=15,.range_age_ms=180};
    NavRange ranges[4]={{.stamp_ms=1000,.mm=75,.kind=NAV_HIT}};
    RowPatrol r={0};
    assert(!row_patrol_track_ridges(&r,&cfg,ranges,1000,1,0));
    ranges[NAV_REAR]=ranges[NAV_FRONT];
    assert(row_patrol_track_ridges(&r,&cfg,ranges,1000,1,0));
    assert(r.wall_width==400.f && r.ridge_limit==ROW_CLEAR_CRUISE_MM_S && r.usable_half_gap==60.f);
    for (int i=0;i<200;++i) row_ridge_speed(&r,1000,31,0,0,180,.01f);
    assert(r.command>105.f); /* Front 106/rear 43 at the recent pinch. */
    assert(row_ridge_can_stop(200.f-.5f*180.f,180) && !row_ridge_can_stop(90.f,180));
    r.s=160; ranges[NAV_FRONT].stamp_ms=2100; ranges[NAV_FRONT].mm=65;
    assert(row_patrol_track_ridges(&r,&cfg,ranges,2100,1,9));
    assert(r.wall_s==160 && r.pair_s==0 && r.ridge_limit==100.f);
    r.s=230; ranges[NAV_REAR].stamp_ms=2490; ranges[NAV_REAR].mm=78;
    assert(row_patrol_track_ridges(&r,&cfg,ranges,2490,1,3));
    assert(r.wall_s==230 && r.ridge_limit>90.f);
    r.s=335; ranges[NAV_REAR].stamp_ms=2700; ranges[NAV_REAR].mm=350; /* opening */
    assert(row_patrol_track_ridges(&r,&cfg,ranges,2700,1,3));
    assert(r.wall_s==230 && r.ridge_limit<ROW_SCOUT_MM_S);
    r.s=361;
    assert(!row_patrol_track_ridges(&r,&cfg,ranges,2800,1,3));
    r.s=230;
    assert(!row_patrol_track_ridges(&r,&cfg,ranges,4600,1,3)); /* stalled, no time extension */
    ranges[NAV_FRONT]=ranges[NAV_REAR]=(NavRange){.mm=75,.stamp_ms=4610,.kind=NAV_HIT};
    assert(row_patrol_track_ridges(&r,&cfg,ranges,4610,1,3) && r.ridge_limit==ROW_CLEAR_CRUISE_MM_S);
    ranges[NAV_FRONT].stamp_ms=5000; ranges[NAV_FRONT].mm=8;
    assert(!row_patrol_track_ridges(&r,&cfg,ranges,5000,1,3)); /* a close object is not a gap */
}
static void board_braking_telemetry(void) {
    RowSnapshot s={.run_id=9,.board_ms=440,.phase=RW_SCOUT,.right_trigger=true,.pose_valid=true};
    patrol.open_field=false;patrol.command=220;patrol.velocity=80;
    record_row_detail(&s);
    assert(pending_row_detail.job==9 && pending_row_detail.seq==440 && pending_row_detail.op==27 &&
           !pending_row_detail.status && !pending_row_detail.side && !pending_row_detail.age_ms);
    assert(pending_row_detail.xyz[0]==220 && pending_row_detail.xyz[1]==350 && pending_row_detail.xyz[2]==144);
    assert(row_ridge_can_stop(144,220) && !row_ridge_can_stop(143,220));
    patrol.open_field=true;arc.row.speed=270;arc.row.right_accel=400;
    record_row_detail(&s);
    float peak=270.f+400.f*400.f/(2.f*row_tune.jerk);
    int need=(int)ceilf(.34f*peak+peak*peak/1300.f);
    assert(pending_row_detail.xyz[1]==650 && pending_row_detail.xyz[2]==need);
    assert(arc_row_open_can_stop(&arc.row,(float)need,220) && !arc_row_open_can_stop(&arc.row,(float)need-1,220));
    VisionPacket decoded={0};uint8_t raw[WIRE_SIZE];VisionParser parser={0};wire_encode(raw,&pending_row_detail);
    for (unsigned i=0;i<WIRE_SIZE;++i) assert(wire_feed(&parser,raw[i],&decoded)==(i+1==WIRE_SIZE));
    assert(decoded.op==27 && decoded.xyz[2]==need);
    s.pose_valid=false;record_row_detail(&s);assert(!pending_row_detail.op);
    s.pose_valid=true;s.right_trigger=false;record_row_detail(&s);assert(!pending_row_detail.op);
    s.right_trigger=true;s.phase=RW_STATION;record_row_detail(&s);assert(!pending_row_detail.op);
}
static void ridge_speed_and_remote_start(void) {
    RowPatrol r={0}; float dt=.01f;
    /* Recorded line errors on the previous run crossed 18 repeatedly.
       Verify the actual order accelerates/decelerates continuously, including
       full alignment hold and release, and preserves the sign symmetry. */
    const float offsets[]={10,17,19,25,18,-19,28,0,45,0};
    for(unsigned k=0;k<sizeof offsets/sizeof offsets[0];++k) {
        for(unsigned j=0;j<100;++j) {
            float old=r.command, v=row_ridge_speed(&r,600.f,offsets[k],0,0,140.f,dt);
            assert(v-old<=2.51f && old-v<=3.51f && v>=0.f);
        }
        if (fabsf(offsets[k])<=28.f) assert(r.command>20.f);
        if (offsets[k]==45.f) assert(r.command==0.f);
    }
    assert(r.command==140.f);
    for (unsigned j=0;j<100;++j) row_ridge_speed(&r,600,0,6,14,140,dt);
    assert(r.command==0.f && !row_ridge_can_stop(5,140) && row_ridge_can_stop(80,140));
    cold_boot(0,true);
    range_on=true; at_home=true; park_fails=false; manual.request=false;
    unsigned moves=nonzero_syncs, queries=stow_queries;
    command("row220 remote"); assert(strstr(remote_reply,"start=1 stop=1") && state==READY);
    command("row220 lasers"); assert(strstr(laser_reply,"/-1/-1") && nonzero_syncs==moves);
    command("row220 start right"); assert(strstr(remote_reply,"STARTED") && !patrol.open_field);
    advance(100);
    uint32_t run=patrol.run_id; assert(run && patrol.phase==RW_WAIT && row_right_trigger);
    command("row220 start right"); assert(strstr(remote_reply,"ALREADY ACTIVE") && patrol.run_id==run);
    assert(request(V_ROW_READY,0,0,0)==RW_NOT_READY && request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED);
    await_s(240); assert(patrol.command>110.f && patrol.command<=180.f);
    assert(brake_packets && last_brake.job==run && last_brake.xyz[1]==350);
    clear_view(sim_ms-600); assert(!patrol.clear_ms);
    clear_view(sim_ms); clear_view(sim_ms); assert(!patrol.confirmed_clear);
    advance(120); clear_view(sim_ms); assert(patrol.confirmed_clear);
    advance(440); assert(patrol.command>300.f);
    assert(request(V_ROW_PLAN,7,(int)patrol.s+80,0)==RW_NOT_READY);
    advance(1100); assert(patrol.command<=181.f); /* no new images */
    command("row220 start right"); assert(patrol.run_id==run && patrol.phase==RW_SCOUT && stow_queries==queries+1);
    assert(request(V_ROW_PLAN,1,(int)patrol.s+6,0)==RW_NOT_READY && !patrol.target_id);
    observation(run,sim_ms,0,0); advance(300);
    clear_view(sim_ms); assert(!patrol.confirmed_clear);
    assert(row_observing(sim_ms) && patrol.command<=100.1f);
    assert(request(V_ROW_PLAN,2,(int)patrol.s+120,0)==RW_ACCEPTED);
    advance(100); assert(patrol.command<=100.1f && patrol.phase==RW_APPROACH);
    sim_keys=1; advance(32); command("row220 start right");
    assert(state!=RUN && patrol.run_id==run && strstr(remote_reply,"REFUSED"));
    sim_keys=0; advance(500); assert(state==STOPPED);
}
static void idle_wheel_feedback_report(void) {
    protected_mask=1u<<3;  /* right-front, second slot on CAN1 */
    cold_boot(0,true); advance(100);
    command("row220 can");
    assert(strstr(wheel_reply," flags=01/0D/01/01 rpm=0/0/0/0"));
    bus.stop[2].flags_ms=sim_ms-bus.c.fresh_ms-1u;
    bus.speed_mask&=(uint8_t)~(1u<<1);
    bus.speed_rpm[0]=-6.f;
    command("row220 can");
    assert(strstr(wheel_reply," flags=01/0D/-/01 rpm=-6/-/0/0"));
    protected_mask=0;
}
static void idle_four_wheel_power(void) {
    cold_boot(0,true);bus.idle_waiting=false;
    unsigned sent=power_requests,moves=nonzero_syncs,stops=stop_requests;
    command("row220 power");power_poll(sim_ms);
    const uint8_t ops[]={0x24,0x27,0x3a,0x42,0x1a};
    for (unsigned id=1;id<=4;++id) for (unsigned k=0;k<sizeof ops;++k) {
        assert(power_request.id==id<<8 && power_request.data[0]==ops[k]);
        assert(power_request.data[power_request.dlc-1]==0x6b);
        uint8_t data[31]={0x21,0x15};unsigned n=3;
        if (k==3) {
            assert(power_request.dlc==3 && power_request.data[1]==0x6c);
            n=31;data[10]=4;data[11]=0xb0;data[12]=0xb;data[13]=0x80;
            data[14]=0xf;data[15]=0xa0;data[18]=(uint8_t)id;
            data[21]=1;data[23]=8;data[24]=8;data[25]=0x98;data[26]=7;data[27]=0xd0;
        } else if (k==4) {
            n=id==1?2:3;
            data[n-2]=id==1?0x06:(id==2?0x86:0x04);
        } else if (k==2) {n=2;data[0]=0x0d;}
        else {assert(power_request.dlc==2);data[0]=0x1;data[1]=0x2;}
        data[n-1]=0x6b;
        for (unsigned o=0;o<n;o+=7) {
            unsigned take=n-o>7?7:n-o;
            mc_frame_t f={0}; f.id=(id<<8)|(o/7);f.dlc=(uint8_t)(take+1);
            f.data[0]=ops[k];memcpy(f.data+1,data+o,take);app_can_rx(&f,sim_ms);
        }
        power_poll(++sim_ms);
        assert(strstr(power_reply,k==0?"bus_mV=258":k==1?"phase_mA=258":k==2?"enabled=1 stall=1 protected=1":
                      k==3?"open_mA=1200 closed_stall_max_mA=2944 output_limit_raw=4000":
                      id==1?"fw=EMM loop=1 raw_per_rpm=1":id==2?"fw=EMM loop=1 raw_per_rpm=10":"fw=X loop=1 raw_per_rpm=0"));
        if (k==3) assert(strstr(guard_reply,"stall_guard=1 stall_rpm=8 stall_mA=2200 stall_ms=2000"));
    }
    assert(power_requests==sent+20 && !power_read.id && nonzero_syncs==moves && stop_requests==stops);
    command("row220 power");power_poll(sim_ms);sim_ms+=230;power_poll(sim_ms);
    assert(strstr(power_reply,"id=1 op=24 TIMEOUT"));
    state=RUN;power_poll(++sim_ms);assert(!power_read.id && strstr(power_reply,"CANCEL ACTIVE"));
    command("row220 power");assert(strstr(power_reply,"BUSY") && !power_read.id);
}
static void wheel_stall_config_roundtrip(void) {
    /* Include non-default values to catch writes reconstructed from defaults. */
    static const uint8_t sample[31]={
        0x21,0x15,0x19,2,3,2,1,0x20,1,0,4,0xb0,0x0b,0xb8,0x10,0x25,
        5,7,0,0,1,1,0,9,0x08,0x9b,0x05,0xdd,0,7,0x6b
    };
    cold_boot(0,true);
    unsigned moves=nonzero_syncs;
    char cmd[32];
    for (uint8_t id=1;id<=4;++id) {
        config_id=id;
        memcpy(config_bytes,sample,sizeof sample); config_bytes[18]=id;
        config_reads=config_frames=0;
        snprintf(cmd,sizeof cmd,"row220 stall-read %u",(unsigned)id);
        command(cmd); advance(1000);
        assert(strstr(config_result,"result=READ") && config_reads==1 && config_frames==0);
        snprintf(cmd,sizeof cmd,"row220 stall-off %u",(unsigned)id);
        command(cmd); advance(1000);
        assert(strstr(config_result,"result=VERIFIED") && config_reads==3 && config_frames==5);
        command(cmd); advance(1000);
        assert(strstr(config_result,"result=ALREADY_OFF") && config_reads==4 && config_frames==5);
    }
    config_reads=config_frames=0; config_bytes[21]=1;
    corrupt_config_readback=true;
    command("row220 stall-off 4"); advance(1300);
    assert(strstr(config_result,"result=MISMATCH") && config_reads>=2 && config_frames==5);
    corrupt_config_readback=false;
    config_reads=config_frames=0; config_bytes[21]=1;
    drop_config_ack=true;
    command("row220 stall-off 4"); advance(1300);
    assert(strstr(config_result,"result=VERIFIED") && config_reads==2 && config_frames==5);
    drop_config_ack=false;
    config_reads=config_frames=0; config_bytes[21]=1;
    drop_middle_fragment=true;
    command("row220 stall-off 4"); advance(1000);
    assert(strstr(config_result,"result=FORMAT") && config_reads==1 && config_frames==0);
    drop_middle_fragment=false;
    config_reads=config_frames=0; config_bytes[9]=1; config_bytes[21]=1;
    command("row220 stall-off 4"); advance(1000);
    assert(config_reads==1 && config_frames==0 && config_bytes[21]==1);
    command("row220 stall-off 0"); command("row220 stall-off 5"); advance(500);
    assert(config_reads==1 && config_frames==0 && nonzero_syncs==moves);
    config_id=0;
}
static void wheel_torque_config_roundtrip(void) {
    cold_boot(0,true);
    advance(100);
    unsigned moves=nonzero_syncs;
    memset(config_bytes,0,sizeof config_bytes);
    config_bytes[0]=0x21;config_bytes[1]=0x15;config_bytes[30]=0x6b;
    config_bytes[21]=1;
    torque_target=5000;
    torque_changed=0;
    for (unsigned id=1;id<=4;++id) torque_limit[id]=id==3 ? 5000 : 3000;
    command("row220 torque 999"); assert(strstr(torque_summary,"REFUSED RANGE"));
    command("row220 torque 5001"); assert(strstr(torque_summary,"REFUSED RANGE"));
    command("row220 torque 5000"); assert(strstr(torque_summary,"READ ma=5000"));
    command("row220 jog right 100"); assert(state==READY);
    advance(1000);
    assert(strstr(torque_summary,"DONE ma=5000 ok=1") && torque_changed==0x16u);
    for (unsigned id=1;id<=4;++id) {
        assert(torque_limit[id]==5000 && strstr(torque_result[id],"mA=5000"));
        assert(strstr(torque_result[id],id==3?"result=ALREADY":"result=VERIFIED"));
    }
    torque_target=2500; torque_missing_id=2; torque_changed=0;
    command("row220 torque 2500"); advance(1200);
    assert(strstr(torque_summary,"DONE ma=2500 ok=0") && torque_changed==0x1au);
    assert(torque_limit[2]==5000 && strstr(torque_result[2],"mA=0 result=READ_TIMEOUT"));
    assert(torque_limit[4]==2500 && strstr(torque_result[4],"mA=2500 result=VERIFIED"));
    torque_target=2200; torque_missing_id=0; torque_changed=0;
    command("row220 torque 2200"); command("stop"); advance(500);
    assert(strstr(torque_summary,"DONE ma=2200 ok=0") && !torque_changed);
    for (unsigned id=1;id<=4;++id) assert(strstr(torque_result[id],"result=CANCELLED"));
    assert(config_bytes[21]==1 && nonzero_syncs==moves);
    torque_target=config_id=0;
}
static void loaded_lateral_jog_curve(void) {
    const float dt=.01f;
    for (int dir=-1;dir<=1;++dir) {
        RowPatrol jog,baseline;
        row_patrol_init(&jog,dir,0);
        row_patrol_init(&baseline,dir,0);
        float target=dir ? 450.f : (float)ROW_SCOUT_MM_S;
        for (int i=1;i<=210;++i) {
            float old=jog.command;
            float v=row_jog_speed(&jog,800.f,0.f,0.f,dt);
            float normal=row_ridge_speed(&baseline,800.f,0.f,0.f,0.f,ROW_SCOUT_MM_S,dt);
            if (!dir) { assert(v==normal); continue; }
            assert(v>=old && v-old<=3.21f && v<=target);
            if (i==1) assert(v<.2f);
            if (i>=200) assert(v==target);
        }
        /* Identical near-target deceleration, down to a stopped motor. */
        for (int i=0;i<145;++i) {
            float remaining=fmaxf(0.f,28.f-(float)i);
            assert(row_jog_speed(&jog,remaining,0.f,0.f,dt)==
                   row_ridge_speed(&baseline,remaining,0.f,0.f,0.f,target,dt));
        }
        assert(jog.command==0.f);
    }
}
static void long_auto_pick_start(void) {
    range_on=false; at_home=true; park_fails=false; cold_boot(0,true);
    command("row220 mode open");
    command("row220 jog pick left 75000 speed 280");
    assert(state==RUN && mission==ROW220 && patrol.phase==RW_WAIT && patrol.open_field);
    assert(patrol.auto_pick_jog && patrol.direction==1 && patrol.route_mm==75000 &&
           patrol.stop_mm==75000 && patrol.jog_speed_limit_mm_s==280.f);
    advance(120);
    assert(auto_pick_state.job==patrol.run_id && auto_pick_state.status==RW_WAIT &&
           (uint16_t)auto_pick_state.claw[1]==9464 && auto_pick_state.claw[2]==1);
    assert(request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED);
    advance(350);
    assert(patrol.phase==RW_SCOUT && patrol.stop_mm==75000);
    command("stop"); advance(500);
    assert(state==STOPPED);
}
static RowReply servo_request_at(uint8_t op,int stop,uint32_t frame,uint8_t lean) {
    VisionPacket p={.op=op,.job=patrol.run_id,.seq=patrol.target_id};
    p.xyz[0]=(int16_t)stop; p.xyz[1]=(int16_t)((uint32_t)stop>>16);
    p.xyz[2]=lean;
    p.claw[0]=(int16_t)frame; p.claw[1]=(int16_t)(frame>>16);
    p.age_ms=(uint16_t)(sim_ms-frame);
    eth_packet(&p,sim_ms,sim_ms);
    return (RowReply)receipt.status;
}
static void ridge_visual_servo(void) {
    physical_midline_mm=10.f; range_on=true; at_home=true; park_fails=false;
    cold_boot(0,true);
    feed_rate=true;
    advance(400);
    command("row220 jog pick ridge left 2400 rearover 10");
    if (state!=RUN) fprintf(stderr,"servo departure refused: %s",jog_reply);
    assert(state==RUN && patrol.phase==RW_WAIT);
    advance(120);
    assert(request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED);
    await_s(70.f);
    assert(bus.c.period_ms==ROW_SCOUT_CAN_PERIOD_MS);
    VisionPacket plan={.op=V_ROW_JOG_PLAN,.job=patrol.run_id,.seq=1,
                       .xyz={380,0,(int16_t)(380-lroundf(patrol.s))}};
    eth_packet(&plan,sim_ms,sim_ms);
    assert(receipt.status==RW_ACCEPTED);
    advance(80);
    assert(servo_request_at(V_ROW_RETARGET,420,sim_ms,0)==RW_NOT_READY);
    assert(servo_request_at(V_ROW_RETARGET,389,sim_ms,28)==RW_NOT_READY);
    assert(servo_request_at(V_ROW_RETARGET,389,sim_ms,0)==RW_ACCEPTED);
    assert(patrol.stop_mm==389 && patrol.phase==RW_APPROACH && patrol.target_id==1);
    record_row_detail(&(RowSnapshot){.servo_enabled=true,.phase=RW_APPROACH,.target_id=1});
    assert(pending_row_detail.claw[2]==4 && pending_row_detail.age_ms==0);
    advance(5);
    assert(sim_ms-control_ms<5u && bus.c.period_ms==ROW_SCOUT_CAN_PERIOD_MS);
    uint32_t last_control=control_ms;
    advance(5);
    assert(control_ms-last_control==5u && bus.sample_interval_ms>=10u && bus.sample_interval_ms<25u);
    assert(row_left_command>0.f && row_forward_command==0.f && fabsf(patrol.line_x)>8.f);
    alignment_fixture=3;
    advance(20);
    assert(row_left_command>0.f && row_forward_command==0.f);
    alignment_fixture=0;
    range_on=false;
    advance(400);
    assert(state==RUN && patrol.phase==RW_APPROACH && row_left_command>0.f);
    range_on=true;
    advance(120);
    assert(patrol.phase==RW_APPROACH && row_left_command>0.f && row_forward_command==0.f);
    for (unsigned i=0;i<350 && patrol.phase==RW_APPROACH;++i) advance(20);
    assert(patrol.phase==RW_STATION && fabsf(patrol.s-389.f)<6.f);
    assert(fabsf(bus.od.x_mm)<2.f && fabsf(patrol.line_x)>8.f);
    unsigned arms_before=arm_calls;
    for (int sign=1;sign>=-1;sign-=2) {
        advance(120);
        int start=(int)lroundf(patrol.s), goal=start+sign*18;
        assert(servo_request_at(V_ROW_FINE,goal,patrol.station_since,0)==RW_STALE);
        assert(servo_request_at(V_ROW_FINE,goal,sim_ms,0)==RW_ACCEPTED);
        assert(request(V_ROW_PICK,1,0,1)==RW_NOT_READY);
        for (unsigned i=0;i<155 && patrol.fine_since;++i) advance(20);
        assert(patrol.phase==RW_STATION && patrol.resting && fabsf(patrol.s-goal)<6.f);
        assert(patrol.target_id==1 && arm_calls==arms_before);
    }
    advance(120);
    assert(servo_request_at(V_ROW_FINE,410,sim_ms,0)==RW_NOT_READY);
    /* A soft fine-align guard (laser dropout) must return smoothly to station without aborting. */
    range_on=false;
    advance(150);
    assert(servo_request_at(V_ROW_FINE,(int)lroundf(patrol.s)+10,sim_ms,0)==RW_NOT_READY);
    range_on=true;
    assert(state==RUN && patrol.phase==RW_STATION && patrol.resting);
    assert(request(V_ROW_PICK,1,0,1)==RW_ACCEPTED);
    advance(1000);
    assert(arm_calls==arms_before+1);
    command("stop"); advance(450);
    assert(state==STOPPED && bus.stop_confirmed);
    cold_boot(0,true); advance(400);
    command("row220 jog pick ridge left 2400 rearover 10"); advance(120);
    assert(request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED);
    await_s(70.f);
    plan=(VisionPacket){.op=V_ROW_JOG_PLAN,.job=patrol.run_id,.seq=1,
                        .xyz={380,0,(int16_t)(380-lroundf(patrol.s))}};
    eth_packet(&plan,sim_ms,sim_ms);
    assert(receipt.status==RW_ACCEPTED);
    VisionPacket queued_pick={.op=V_ROW_QUEUE_PICK,.job=patrol.run_id,.seq=1,.xyz={(int16_t)sim_ms,
                             (int16_t)(sim_ms>>16),0},.claw={1,1300,0}};
    eth_packet(&queued_pick,sim_ms,sim_ms);
    assert(receipt.status==RW_ACCEPTED);
    arms_before=arm_calls;
    for (unsigned i=0;i<350 && patrol.phase==RW_APPROACH;++i) advance(20);
    assert(patrol.phase==RW_PICKING && patrol.resting && arm_calls==arms_before+1);
    assert(receipt.claw[0]==V_ROW_PICK && receipt.xyz[0]==receipt.claw[1]);
    advance(1000);
    assert(arm_calls==arms_before+1);
    command("stop"); advance(450);
    assert(state==STOPPED && bus.stop_confirmed);
    NavRange ranges[4]={{42.f,sim_ms,NAV_HIT}};
    patrol.lean_target_mm=60.f;
    patrol.lean_offset_mm=50.f;
    patrol.line_x=25.f;
    bus.od.x_mm=37.f;
    assert(fabsf(guarded_lean_update(ranges,sim_ms,.2f)-34.f)<.01f);
    feed_rate=false;
    physical_midline_mm=25.f;
}
static void bounded_jogs(void) {
    range_on=false; at_home=true; park_fails=false; cold_boot(0,true);
    unsigned states_before=right_states,arms_before=arm_calls,stows_before=stow_queries;
    command("row220 jog right 19"); assert(state==READY && strstr(jog_reply,"REFUSED"));
    command("row220 jog left 2147483648"); assert(state==READY && strstr(jog_reply,"REFUSED"));
    command("row220 jog forward 2200"); assert(state==READY && strstr(jog_reply,"REFUSED"));
    command("row220 jog left 100x"); assert(state==READY && strstr(jog_reply,"REFUSED"));
    command("row220 scale right 1000 800"); assert(lateral_milli[0]==800 && lateral_milli[1]==1000);
    cold_boot(0,true); assert(lateral_milli[0]==800);
    const char *cmd[]={"row220 jog forward 1000","row220 jog right 100","row220 jog left"};
    for (int i=0;i<3;++i) {
        command(cmd[i]);
        assert(mission==BASE_JOG && state==RUN && patrol.run_id);
        assert(bus.lateral_scale==(i==1?.8f:1.f));
        uint32_t run=patrol.run_id; advance(300);
        command("row220 jog right 50"); assert(strstr(jog_reply,"REFUSED") && patrol.run_id==run);
        command("row220 scale right 1000 600"); assert(lateral_milli[0]==800);
        uint32_t deadline=sim_ms+18000;
        while(state==RUN && sim_ms<deadline) advance(10);
        advance(250);
        assert(state==DONE && bus.stop_confirmed && fabsf(patrol.s-patrol.stop_mm)<=6.f);
        assert(strstr(jog_reply,"ROWJOG DONE") && strstr(jog_reply,"raw_mm=") && strstr(jog_reply,"start_ms="));
        char end_field[32];
        snprintf(end_field,sizeof end_field," end_ms=%lu ",(unsigned long)jog_end_ms);
        assert(jog_end_ms>=patrol.since && strstr(jog_reply,end_field));
        advance(100); command("row220 status"); assert(strstr(jog_reply,end_field));
        if (i==0) assert(fabsf(bus.od.x_mm-1000.f)<=6.f && fabsf(bus.od.y_mm)<1.f);
        else {
            assert(bus.od.y_mm*patrol.direction>90.f && fabsf(bus.od.x_mm)<1.f);
            assert(fabsf(bus.od.y_mm-bus.raw_y_mm*bus.lateral_scale)<.1f);
        }
        assert(arms_before==arm_calls && stows_before==stow_queries && right_states==states_before);
    }
    assert(load_wheels[0]==15 && load_wheels[1]==15 && load_reports==load_requests);
    unsigned samples=load_reports,attempts=load_requests;
    load_drop=true;
    command("row220 jog right 20"); advance(2800);
    assert(state==DONE && patrol.s>=14.f && patrol.s<=26.f && bus.stop_confirmed);
    assert(load_requests>attempts && load_reports==samples);
    load_drop=false; load_busy=true;
    command("row220 jog left 1000");advance(800);
    command("stop");advance(300);
    assert(state==STOPPED && patrol.s<200 && bus.stop_confirmed && !strcmp(reason,"UART"));
    command("row220 scale right 1000 1000"); assert(lateral_milli[0]==1000);
    /* A latched drive rejects FE. It can still report independent zero RPM.
       Releasing the physical latch permits only the next explicit jog. */
    protected_mask=reject_stop_mask=1u<<1;
    base_stop(&bus); state=STOPPING; complete_run=false;
    unsigned before=nonzero_syncs;
    advance(400);
    assert(state==STOPPED && bus.fault && bus.stop_confirmed && !bus.stop[0].accepted);
    command("row220 jog right 80");
    assert(strstr(jog_reply,"REFUSED") && nonzero_syncs==before);
    protected_mask=reject_stop_mask=0;
    advance(300); assert(state==STOPPED && nonzero_syncs==before);
    command("row220 jog right 80"); assert(state==RUN && mission==BASE_JOG);
    advance(4000);
    assert(state==DONE && patrol.s>74.f && nonzero_syncs>before);
    assert(load_reports==samples);
    load_busy=false;
    bus.c.period_ms=20;
    command("row220 jog right 100"); advance(4000);
    assert(state==DONE && load_reports>samples);
}
static void long_right_jog(void) {
    feed_rate=true;
    cold_boot(0,true);
    float peak=0.f;
    unsigned vision=right_states, stows=stow_queries, picks=arm_calls;
    range_on=false;
    command("row220 jog right 2200");
    assert(state==RUN && mission==BASE_JOG);
    uint32_t started=sim_ms;
    while ((state==RUN || state==STOPPING) && sim_ms-started<10000) {
        advance(1);
        peak=fmaxf(peak,patrol.command);
    }
    fprintf(stderr,"2200 right jog simulated: %lu ms from RUN to DONE, peak %.1f mm/s, encoder %.1f mm\n",
            (unsigned long)(sim_ms-started),peak,patrol.s);
    assert(state==DONE && bus.stop_confirmed && sim_ms-started<=5000);
    assert(peak>650.f && peak<=850.f && fabsf(patrol.s-2200.f)<=6.f);
    assert(right_states==vision && stow_queries==stows && arm_calls==picks);

    /* If feedback stops following during acceleration, do not carry the
       previous ramp onward. Release speed continuously to the launch limit. */
    RowPatrol r;
    row_patrol_init(&r,-1,0);
    for (unsigned t=0;t<150 && r.command<=400.f;t++) row_lateral_2200_speed(&r,1500.f,0.f,0.f,true,.01f);
    assert(r.command>400.f && r.command<850.f);
    for (unsigned t=0;t<150;t++) {
        float last=r.command;
        float v=row_lateral_2200_speed(&r,1500.f,0.f,0.f,false,.01f);
        assert(v<=last && last-v<=11.01f);
    }
    assert(r.command==100.f);

    /* Three moving encoders cannot qualify a fourth, stationary wheel. */
    advance(300); locked_wheel_mask=1u<<1;
    command("row220 jog right 2200"); assert(state==RUN);
    for (int i=0;i<200;i++) {
        advance(10);
        assert(patrol.command<=100.f && patrol.jog_cruise_rise_s==0.f);
    }
    command("stop"); advance(300);
    assert(state==STOPPED && bus.stop_confirmed);
    locked_wheel_mask=0; range_on=true;
}
static void extended_right_jog(void) {
    float previous_midline=physical_midline_mm;
    physical_midline_mm=0.f;
    feed_rate=true;
    for (unsigned guided=0;guided<2;++guided) {
        range_on=guided!=0;
        cold_boot(0,true);
        command("row220 remote");
        assert(strstr(remote_reply,"jog_long=1 jog_auto_pick=1") &&
               strstr(remote_reply,"jog_speed_max_mm_s=470"));
        if (guided) {
            command("row220 jog right 4000");
            assert(state==READY && strstr(jog_reply,"measured rearover"));
        }
        command(guided ? "row220 jog ridge right 4000 rearover 10 speed 340"
                       : "row220 jog right 4000 rearover 10");
        if (state!=RUN) fprintf(stderr,"4000 jog start failed: %s",jog_reply);
        assert(state==RUN && patrol.stop_mm==4000 && patrol.jog_rolling_profile &&
               patrol.have_line==(guided!=0));
        float peak=0.f;
        uint32_t started=sim_ms;
        while ((state==RUN || state==STOPPING) && sim_ms-started<18000) {
            advance(1);
            peak=fmaxf(peak,patrol.command);
        }
        assert(state==DONE && bus.stop_confirmed && fabsf(patrol.s-4000.f)<=6.f);
        assert(guided ? peak>320.f && peak<=340.01f : peak>650.f && peak<=850.01f);
        fprintf(stderr,"4000 right simulated (ridge=%u): %lu ms, peak %.1f mm/s, encoder %.1f mm\n",
                guided,(unsigned long)(sim_ms-started),peak,patrol.s);
    }
    cold_boot(0,true);
    command("row220 jog right 1000 speed 79");
    assert(state==READY && strstr(jog_reply,"REFUSED speed"));
    command("row220 jog left 1000 speed 471");
    assert(state==READY && strstr(jog_reply,"REFUSED speed"));
    command("row220 jog forward 1000 speed 150");
    assert(state==READY && strstr(jog_reply,"REFUSED speed"));
    command("row220 jog left 1000 speed 240");
    assert(state==READY && strstr(jog_reply,"measured rearover"));
    command("row220 jog left 1000 rearover 10 speed 240");
    assert(state==RUN && patrol.jog_rolling_profile && patrol.have_line);
    advance(2600);
    assert(patrol.command>180.f && patrol.command<=240.01f);
    command("stop");
    advance(500);
    assert(state==STOPPED && bus.stop_confirmed);
    physical_midline_mm=previous_midline;
}
static void ridge_centered_jogs(void) {
    /* Each run starts 25 mm off center on a different side of the aisle.
       Equalizing front/rear clearances must follow the physical normal
       regardless of whether the wheels travel to the left or right. */
    range_on=true;
    for (int side=-1; side<=1; side+=2) {
        physical_midline_mm=25.f*side;
        cold_boot(0,true);
        command(side<0 ? "row220 jog right 1000" : "row220 jog left 1000");
        assert(state==RUN && mission==BASE_JOG);
        advance(400);
        assert(patrol.have_line && row_forward_command*side>0.f);
        assert(bus.od.x_mm*side>0.f);
        advance(15000);
        fprintf(stderr,"ridge jog dir=%d state=%d reason=%s s=%.1f x=%.1f center=%.1f\n",side,state,reason,patrol.s,bus.od.x_mm,patrol.line_x);
        assert(state==DONE && bus.stop_confirmed && fabsf(patrol.s-1000.f)<=6.f);
        assert(fabsf(bus.od.x_mm-physical_midline_mm)<=5.f);
    }
    physical_midline_mm=0.f;
    cold_boot(0,true);
    int original_overhang=jog_rear_overhang_mm;
    command("cfg rearover 65");
    command("row220 jog ridge right 2200");
    /* 85 raw mm minus 65 overhang leaves 20 mm to the rear plate,
       under its configured 15 + 10 mm reserve. */
    assert(state==READY && strstr(jog_reply,"REFUSED ridge clearance"));
    jog_rear_overhang_mm=original_overhang;
    cold_boot(0,true);
    command("row220 jog right 1000"); advance(700);
    assert(patrol.have_line && fabsf(bus.od.x_mm)<1.f && fabsf(row_forward_command)<1.f);
    float departure=simulated_yaw;
    for (int sign=-1;sign<=1;sign+=2) {
        simulated_yaw=departure+2.5f*sign;
        float previous=row_turn;
        for (int step=0;step<40;++step) {
            advance(10);
            assert(fabsf(row_turn)<=12.01f && fabsf(row_turn-previous)<3.f);
            previous=row_turn;
        }
        assert(row_turn*sign<0.f);
    }
    simulated_yaw=departure;
    range_on=false; advance(2400);
    assert(!wheel[1] && !wheel[2] && !wheel[3] && !wheel[4]);
    assert(patrol.s<600.f);
    range_on=true;
    physical_midline_mm=25.f;
}
static void ridge_jog_acquisition(void) {
    cold_boot(0,true);
    unsigned before=nonzero_syncs;
    range_on=false;
    command("row220 jog ridge right 1000"); advance(120);
    assert(state==READY && nonzero_syncs==before);
    range_on=true;
    rear_range_age_ms=150; /* Valid individual reading, unsynchronized pair. */
    command("row220 jog ridge left 300"); advance(120);
    assert(state==READY && nonzero_syncs==before);
    rear_range_age_ms=0; rear_range_bias_mm=500.f;
    command("row220 jog ridge right 2200"); advance(120);
    assert(state==READY && nonzero_syncs==before);
    rear_range_bias_mm=0.f;
    command("row220 jog ridge right 2200");
    assert(state==READY && strstr(jog_reply,"measured rearover") && nonzero_syncs==before);
    command("row220 jog ridge left 2200 rearover 201");
    assert(state==READY && !jog_rear_overhang_set && strstr(jog_reply,"REFUSED"));
    command("row220 jog ridge right 2200 rearover 65");
    assert(state==READY && !jog_rear_overhang_set && strstr(jog_reply,"ridge clearance"));
    unsigned vision=right_states,stows=stow_queries,picks=arm_calls;
    const int offsets[]={0,25,-25};
    for (unsigned i=0;i<sizeof offsets/sizeof offsets[0];++i) {
        int offset=offsets[i];
        physical_midline_mm=(float)offset;
        command(i==0 ? "row220 jog ridge right 2200 rearover 10" : "row220 jog ridge right 2200");
        assert(state==RUN && patrol.have_line && patrol.direction==-1 && patrol.stop_mm==2200);
        float peak=0.f;
        uint32_t started=sim_ms;
        while ((state==RUN || state==STOPPING) && sim_ms-started<15000) {
            advance(1);
            peak=fmaxf(peak,patrol.command);
        }
        assert(state==DONE && bus.stop_confirmed && fabsf(patrol.s-2200.f)<=6.f);
        assert(fabsf(bus.od.x_mm-physical_midline_mm)<=6.f && arc.row.speed==0.f);
        assert(right_states==vision && stow_queries==stows && arm_calls==picks);
        fprintf(stderr,"ridge right 2200 mm, initial offset=%d: %lu ms, peak %.1f mm/s, center error %.2f mm\n",
                offset,(unsigned long)(sim_ms-started),peak,bus.od.x_mm-physical_midline_mm);
        advance(300);
    }
    /* Explicit OPEN keeps the departure encoder line, even with a good pair. */
    command("row220 mode open"); assert(row_open_selected);
    command("row220 jog left 250"); advance(6000);
    assert(state==DONE && !patrol.have_line && fabsf(bus.od.x_mm)<1.f);
    assert(fabsf(patrol.s-250.f)<=6.f);
    /* An ordinary jog which started in open space does not capture a
       different centerline halfway through when a local object appears. */
    command("row220 mode ridges"); assert(!row_open_selected);
    range_on=false; command("row220 jog right 250"); advance(500);
    range_on=true; advance(6000);
    assert(state==DONE && !patrol.have_line && fabsf(bus.od.x_mm)<1.f);
    command("row220 jog forward 1000"); advance(16000);
    assert(state==DONE && !patrol.have_line && fabsf(bus.od.y_mm)<1.f);
}
static void loaded_normal_drift(void) {
    const float slip[]={.20f,0.f,-.20f};
    physical_midline_mm=0.f; range_on=true; sample_moving_ranges=true;
    for (unsigned i=0;i<sizeof slip/sizeof slip[0];++i) {
        lateral_slip_ratio=slip[i];
        ground_x=ground_yaw=ground_right_mm=0.f;
        memset(captured_faces,0,sizeof captured_faces);
        cold_boot(0,true);
        command("row220 jog ridge right 2200 rearover 10");
        assert(state==RUN && patrol.have_line);
        uint32_t start=sim_ms;
        float min_gap=75.f,peak=0.f,max_yaw=0.f,max_error=0.f;
        while ((state==RUN || state==STOPPING) && sim_ms-start<30000u) {
            advance(1);
            if (sim_ms-start==300u) ground_yaw+=.8f;
            float theta=.01745329f*ground_yaw;
            float hull=.5f*(fabsf(cosf(theta))*bus.nav.body_length+fabsf(sinf(theta))*bus.nav.body_width);
            float offset=fabsf(ground_x-physical_midline_mm);
            min_gap=fminf(min_gap,200.f-hull-offset);
            max_error=fmaxf(max_error,offset);max_yaw=fmaxf(max_yaw,fabsf(ground_yaw));
            peak=fmaxf(peak,patrol.command);
        }
        fprintf(stderr,"ground slip=%+.2f: %lu ms, peak=%.1f, min gap=%.1f, max offset=%.1f yaw=%.2f, x=%.1f, od x=%.1f, right=%.1f s=%.1f %s\n",
                slip[i],(unsigned long)(sim_ms-start),peak,min_gap,max_error,max_yaw,ground_x,bus.od.x_mm,ground_right_mm,patrol.s,reason);
        assert(min_gap>=bus.nav.margin && state==DONE && bus.stop_confirmed);
        assert(fabsf(patrol.s-2200.f)<=6.f && fabsf(ground_right_mm-2200.f)<10.f);
        assert(fabsf(ground_x-physical_midline_mm)<10.f && max_yaw<=2.0f);
    }
    sample_moving_ranges=false; lateral_slip_ratio=0.f; physical_midline_mm=25.f;
}

/* Exercise the same single-leg UART commands that the PC emits. The ground
   frame and the gyro keep running across reversals and the encoder is reset
   by the production start path for each new leg. */
static void directional_training(void) {
    range_on=true; feed_rate=true; sample_moving_ranges=true;
    physical_midline_mm=ground_x=ground_yaw=ground_right_mm=0.f;
    saved_learning=0; learning_writes=0;
    cold_boot(0,true);
    unsigned before=nonzero_syncs;
    command("row220 train begin"); assert(strstr(train_reply,"REFUSED measured rearover"));
    command("row220 train begin -1"); assert(strstr(train_reply,"REFUSED"));
    command("row220 train begin 201"); assert(strstr(train_reply,"REFUSED"));
    command("row220 train begin 10"); assert(strstr(train_reply,"READY"));
    uint16_t prior_scale=lateral_milli[0];
    command("row220 scale right 1000 750"); assert(lateral_milli[0]==prior_scale);
    command("row220 train left 2200"); advance(100);
    assert(state==READY && nonzero_syncs==before && strstr(train_reply,"REFUSED"));
    float reference=simulated_yaw;
    int expected_right=jog_slip_milli[0],expected_left=jog_slip_milli[1];
    float expected_yaw_trim[2]={0};
    unsigned vision=right_states, stows=stow_queries, picks=arm_calls;
    emit_score_sim=getenv("MANGO_SCORE_SIM")!=NULL;
    const char *validation=getenv("MANGO_SCORE_VALIDATION");
    int replay[4];
    if (validation) assert(sscanf(validation,"%d %d %d %d",&replay[0],&replay[1],&replay[2],&replay[3])==4);
    for (unsigned leg=0;leg<10;++leg) {
        bool left=(leg%2u)!=0;
        unsigned before_trace=training_trace_count,before_stop_trace=training_stop_trace_count;
        unsigned before_candidate=training_candidate_count;
        float from=ground_right_mm;
        /* The two travel directions have different physical slip: learning
           to cancel +100 mm/m on right needs a different sign from left. */
        lateral_slip_ratio=left?.14f:.10f;
        turn_bias_at_500=left?-.8f:1.1f;
        if (leg) {ground_yaw+=.4f;advance(150);}
        /* The PC selects these two configurations from the first eight
           scored passes. Repeat exactly that setting on its fifth pass. */
        if (validation && leg>=8) {
            int params[4]={jog_slip_milli[0],(int)lroundf(training.bias[0]*100.f),
                           jog_slip_milli[1],(int)lroundf(training.bias[1]*100.f)};
            params[2*left]=replay[2*left]; params[2*left+1]=replay[2*left+1];
            char cmd[90];
            snprintf(cmd,sizeof cmd,"row220 train profile %d %d %d %d",params[0],params[1],params[2],params[3]);
            command(cmd);
            expected_right=params[0];expected_left=params[2];
            expected_yaw_trim[0]=params[1]*.01f;expected_yaw_trim[1]=params[3]*.01f;
        }
        command(left?"row220 train left 2200":"row220 train right 2200");
        assert(state==RUN && patrol.direction==(left?1:-1) && patrol.have_line);
        assert(fabsf(yaw0-reference)<.02f);
        assert(fabsf(trim-expected_yaw_trim[left])<.001f);
        assert(fabsf(1000.f*patrol.slip_ratio-(left?expected_left:expected_right))<=1.f);
        unsigned started=sim_ms;
        float peak=0.f,min_clear=75.f,max_center_offset=0.f,min_cruise=850.f,max_step=0.f;
        while ((state==RUN || state==STOPPING) && sim_ms-started<10000u) {
            float previous=patrol.command;
            advance(1);
            float theta=.01745329f*ground_yaw;
            float half=.5f*(fabsf(cosf(theta))*bus.nav.body_length+fabsf(sinf(theta))*bus.nav.body_width);
            float offset=fabsf(ground_x-physical_midline_mm);
            min_clear=fminf(min_clear,200.f-half-offset);
            max_center_offset=fmaxf(max_center_offset,offset);
            peak=fmaxf(peak,patrol.command);
            if (patrol.s>700.f && patrol.s<1450.f) min_cruise=fminf(min_cruise,patrol.command);
            if (patrol.s<2000.f && state==RUN) max_step=fmaxf(max_step,fabsf(patrol.command-previous));
        }
        assert(training_candidate_count==before_candidate+1 && training_stop_trace_count>before_stop_trace);
        assert(training_trace_count-before_trace>=(sim_ms-started)/100u);
        fprintf(stderr,"training %s #%u %u ms, ground delta %.1f mm, peak/min cruise %.0f/%.0f, max change %.1f, max offset %.1f mm, minimum gap %.1f mm, priors R/L %d/%d, trim %.2f/%.2f\n",
               left?"left":"right",leg+1,sim_ms-started,ground_right_mm-from,peak,min_cruise,max_step,
               max_center_offset,min_clear,jog_slip_milli[0],jog_slip_milli[1],training.bias[0],training.bias[1]);
        assert(state==DONE && bus.stop_confirmed && fabsf(patrol.s-2200.f)<=6.f);
        assert(fabsf(ground_right_mm-from-(left?-2200.f:2200.f))<12.f);
        assert(patrol.slip_sample_count>=10 && patrol.slip_covered_mm>1200.f);
        assert(fabsf(ground_x)<10.f && max_center_offset<40.f && min_clear>=25.f);
        assert(sim_ms-started<=8000u && peak>=450.f && peak<=470.01f && min_cruise>=450.f && max_step<=11.1f);
        assert(right_states==vision && stow_queries==stows && arm_calls==picks && learning_writes==0);
        assert(training.active && !training.leg && training.next==(left?-1:1));
        assert(fabsf(training.bias[!left]-expected_yaw_trim[!left])<.001f);
        expected_yaw_trim[left]=training.bias[left];
        if (left) {
            assert(jog_slip_milli[0]==expected_right);
            assert(jog_slip_milli[1]<0 && abs(jog_slip_milli[1]+140)<abs(expected_left+140)+3);
            expected_left=jog_slip_milli[1];
        } else {
            assert(jog_slip_milli[1]==expected_left);
            assert(abs(jog_slip_milli[0]-100)<abs(expected_right-100)+3);
            expected_right=jog_slip_milli[0];
        }
        command("row220 train pose");
        command("row220 train profile");
        before=nonzero_syncs; advance(450);
        assert(state==DONE && nonzero_syncs==before);
    }
    emit_score_sim=false;
    assert(fabsf(ground_right_mm)<15.f);
    assert(expected_yaw_trim[0]<-.02f && expected_yaw_trim[1]>.02f);
    command("row220 train end");
    command("row220 learn save");
    assert(learning_writes==1);
    cold_boot(0,true);
    assert(jog_slip_milli[0]==expected_right && jog_slip_milli[1]==expected_left);
    command("row220 learn");
    assert(strstr(learn_reply,"left_milli=") && strstr(learn_reply,"right_milli="));
    for (unsigned fault=0;fault<3;++fault) {
        command("row220 train begin 10"); assert(strstr(train_reply,"READY"));
        command("row220 train right 2200"); await_s(700.f);
        if (fault==0) command("stop");
        if (fault==1) range_on=false;
        if (fault==2) ground_yaw+=2.5f;
        advance(500);
        assert(state==STOPPED && bus.stop_confirmed);
        if (fault==1) assert(!strcmp(reason,"RIDGE COVERAGE"));
        if (fault==2) {
            assert(!strcmp(reason,"YAW LIMIT"));
            assert(!training.active && trace_leg.stop_seen && !trace_leg.active);
            assert(abs(trace_leg.stop_yaw100)>=200 && trace_leg.stop_peak100>=abs(trace_leg.stop_yaw100));
            assert(strstr(jog_reply,trace_leg.terminal) && strstr(trace_leg.terminal," endmeta="));
            assert(training_trace_ms==jog_end_ms && trace_leg.stop_ms<=jog_end_ms);
            char frozen[sizeof trace_leg.terminal]; strcpy(frozen,trace_leg.terminal);
            simulated_yaw+=8;advance(100);command("row220 status");
            assert(strstr(jog_reply,frozen)); /* Same archived sample on a later retry. */
            simulated_yaw-=8;
        }
        assert(jog_slip_milli[0]==expected_right && jog_slip_milli[1]==expected_left && learning_writes==1);
        range_on=true;ground_yaw=0.f;advance(150);
        command("row220 train left 2200"); assert(state==STOPPED && strstr(train_reply,"REFUSED"));
    }
    inconsistent_range_rates=true; ground_x=ground_yaw=0.f;
    lateral_slip_ratio=(float)expected_right*.001f+.04f; turn_bias_at_500=.8f;
    advance(350); command("row220 train begin 10");
    assert(strstr(train_reply,"READY"));
    command("row220 train right 2200"); assert(state==RUN);
    advance(12000);
    assert(state==DONE && bus.stop_confirmed);
    assert(patrol.slip_covered_mm<500.f);
    assert(training.bias[0]==0.f && training.bias[1]==0.f);
    assert(jog_slip_milli[0]==expected_right && jog_slip_milli[1]==expected_left && learning_writes==1);
    command("row220 train end"); inconsistent_range_rates=false;
    sample_moving_ranges=false; lateral_slip_ratio=turn_bias_at_500=0.f; physical_midline_mm=25.f;
}
static void train_pose_recovery(void) {
    range_on=feed_rate=sample_moving_ranges=true;
    lateral_slip_ratio=turn_bias_at_500=0.f;
    for (unsigned trial=0;trial<4;++trial) {
        float sign=trial%2u ? -1.f : 1.f;
        physical_midline_mm=ground_yaw=ground_x=ground_right_mm=0.f;
        cold_boot(0,true);
        command("row220 train profile 200 26 -120 -38");
        assert(jog_slip_milli[0]==200 && jog_slip_milli[1]==-120);
        command("row220 train profile 0 12 2 301");
        assert(jog_slip_milli[0]==200 && jog_slip_milli[1]==-120 && strstr(train_reply,"REFUSED"));
        command("row220 train begin 10"); assert(training.active && fabsf(training.bias[0]-.26f)<.001f);
        ground_x=18.f*sign;ground_yaw=1.3f*sign;advance(150);
        if (trial==3) {ground_x=55.f;advance(150);}
        unsigned before=nonzero_syncs;
        command("row220 train right 2200 speed 340");
        if (trial==3) {assert(state!=RUN && nonzero_syncs==before);continue;}
        assert(state==RUN && training.align==ALIGN_START && trace_leg.speed_mm_s==340);
        command("row220 train profile 0 0 0 0");
        assert(jog_slip_milli[0]==200 && fabsf(training.bias[0]-.26f)<.001f);
        if (trial==2) {
            advance(200); command("stop"); advance(500);
            assert(state==STOPPED && !training.active);
            before=nonzero_syncs;advance(500);assert(nonzero_syncs==before);
            continue;
        }
        for (unsigned i=0;i<3700 && state==RUN && training.align;++i) advance(1);
        fprintf(stderr,"start alignment sign=%.0f state=%d why=%s x=%.2f yaw=%.2f s=%.2f\n",
                sign,state,reason,ground_x,ground_yaw,patrol.s);
        assert(state==RUN && training.align==ALIGN_NONE && fabsf(ground_x)<6.5f && fabsf(ground_yaw)<.8f);
        assert(patrol.jog_speed_limit_mm_s==340.f);
        assert(fabsf(ground_right_mm)<2.f);
        await_s(2160.f);
        while (!jog_end_coast && state==RUN) advance(1);
        assert(state==RUN);
        /* A sloping ridge and yaw disturbance near the endpoint force a second
           trim after arrival, in the same run, before DONE may be reported. */
        ground_x=-21.f*sign; ground_yaw=-1.2f*sign;
        bool aligned_end=false;
        for (unsigned i=0;i<5000 && (state==RUN || state==STOPPING);++i) {
            advance(1); aligned_end|=training.align==ALIGN_END;
        }
        fprintf(stderr,"end alignment sign=%.0f state=%d why=%s x=%.2f yaw=%.2f s=%.2f\n",
                sign,state,reason,ground_x,ground_yaw,patrol.s);
        assert(aligned_end && state==DONE && bus.stop_confirmed && training.next==1);
        assert(strstr(trace_leg.terminal,"/340"));
        assert(fabsf(ground_x)<6.5f && fabsf(ground_yaw)<.8f);
        command("row220 train end");
        command("row220 train profile");assert(fabsf(training.bias[1]+.38f)<.001f);
    }
    sample_moving_ranges=false;physical_midline_mm=25.f;
}
static void adaptive_profile_rollback(void) {
    range_on=feed_rate=true;
    physical_midline_mm=0.f;
    for (unsigned mode=0;mode<3;++mode) {
        cold_boot(0,true);
        command("row220 train profile 150 21 -120 -34");
        char begin[48];
        snprintf(begin,sizeof begin,"row220 train begin 10 yaw %ld adaptive",lroundf(imu.sample.yaw_deg*100.f));
        command(begin);
        assert(training.active && training.adaptive);
        command("row220 train profile 90 12 -70 -11");
        assert(jog_slip_milli[0]==90 && jog_slip_milli[1]==-70);
        if (mode==0) command("row220 train end");
        else if (mode==1) {
            command("row220 train right 3000 speed 330");
            assert(state==RUN && trace_leg.speed_mm_s==330);
            command("stop");
            advance(350);
            assert(state==STOPPED && bus.stop_confirmed);
        } else {
            range_on=false;
            advance(300);
            command("row220 train right 3000 speed 330");
            assert(state==READY && strstr(train_reply,"REFUSED"));
            range_on=true;
        }
        assert(!training.active && !training.adaptive);
        assert(jog_slip_milli[0]==150 && jog_slip_milli[1]==-120);
        assert(fabsf(selected_yaw_bias[0]-.21f)<.001f && fabsf(selected_yaw_bias[1]+.34f)<.001f);
    }
    physical_midline_mm=25.f;
}
static void adaptive_three_metre_training(void) {
    range_on=feed_rate=sample_moving_ranges=true;
    lateral_slip_ratio=turn_bias_at_500=0.f;
    physical_midline_mm=ground_yaw=ground_x=ground_right_mm=0.f;
    cold_boot(0,true);
    command("row220 remote");
    assert(strstr(remote_reply,"train_adaptive_mm=3000") &&
           strstr(remote_reply,"train_adaptive_speed_max_mm_s=550"));
    command("row220 train begin 10 adaptive");
    assert(training.active && training.adaptive);
    command("row220 train right 2200");
    assert(state==READY && strstr(train_reply,"REFUSED leg distance"));
    command("row220 train right 3000 speed 551");
    assert(state==READY && strstr(train_reply,"REFUSED speed"));
    for(unsigned side=0;side<2;++side) {
        command(side==0 ? "row220 train right 3000 speed 550" : "row220 train left 3000 speed 550");
        assert(state==RUN && patrol.stop_mm==3000 && trace_leg.speed_mm_s==550);
        uint32_t started=sim_ms;
        float peak=0.f;
        while((state==RUN || state==STOPPING) && sim_ms-started<12000) {
            advance(1);
            peak=fmaxf(peak,patrol.command);
        }
        fprintf(stderr,"adaptive 3000 %s: %lu ms, peak %.1f mm/s, encoder %.1f mm\n",
                side?"left":"right",(unsigned long)(sim_ms-started),peak,patrol.s);
        assert(state==DONE && bus.stop_confirmed && fabsf(patrol.s-3000.f)<=6.f);
        assert(peak>520.f && peak<=550.01f);
        advance(250);
    }
    command("row220 train end");
    assert(!training.active && strstr(trace_leg.terminal,"/550"));
    sample_moving_ranges=false;
    physical_midline_mm=25.f;
}
static void fast_jog_encoder_gate(void) {
    cold_boot(0,true);
    /* Correction can order a wheel to crawl, stop or reverse. Other
       moving wheels must each track the sign of their actual command. */
    const int orders[4]={30,-2,12,0};
    for (int condition=0;condition<3;++condition) {
        memset(&jog_tracking,0,sizeof jog_tracking);
        bus.od_ms=sim_ms;
        patrol.s=30.f;
        assert(!lateral_jog_wheels_follow());
        for (unsigned i=0;i<6;++i) {
            patrol.s+=3.f; bus.od_ms+=20;
            for (unsigned w=0;w<4;++w) {
                int count=(int)lroundf(orders[w]*base_pos_per_rev(&bus)*20.f/60000.f);
                bus.applied[w]=orders[w]*bus.c.sign[w]*bus.c.wire_per_rpm;
                if (w==1) count=0;     /* two rpm of intentional crawl */
                if (w==2 && condition) count=condition==1 ? 0 : -count;
                bus.last_position[w]+=count;
            }
            bool following=lateral_jog_wheels_follow();
            if (i==5) assert(following==(condition==0));
        }
    }
}
static void adaptive_follow_hold(void) {
    cold_boot(0,true);
    memset(&jog_tracking,0,sizeof jog_tracking);
    patrol.have_line=patrol.jog_adaptive=true;patrol.jog_cold_start=false;patrol.s=30.f;
    bus.od_ms=sim_ms;
    assert(!lateral_jog_wheels_follow() && !jog_tracking.follow_hold);
    /* A good window, two moderate misses, a recovery, a reversed wheel, a
       recovery, then stalled progress. Only the first moderate miss qualifies. */
    const int wheel_rpm[]={24,10,10,24,-4,24,24};
    for (unsigned i=0;i<sizeof wheel_rpm/sizeof *wheel_rpm;++i) {
        bus.od_ms+=120u;
        if (i!=6) patrol.s+=6.f;
        for (unsigned w=0;w<4;++w) {
            int rpm=w==0?wheel_rpm[i]:24;
            bus.applied[w]=24*bus.c.sign[w]*bus.c.wire_per_rpm;
            bus.last_position[w]+=lroundf(rpm*base_pos_per_rev(&bus)*120.f/60000.f);
        }
        assert(lateral_jog_wheels_follow()==(i==0 || i==3 || i==5));
        assert(jog_tracking.follow_hold==(i==1));
    }
    cold_boot(0,true);
    RowPatrol r;
    row_patrol_init(&r,-1,0);r.have_line=true;r.ridge_limit=550.f;
    r.jog_start_s=.6f;r.jog_cruise_rise_s=1.25f;r.jog_speed_limit_mm_s=550.f;
    r.command=200.f;r.velocity=135.f;r.jog_follow_hold=true;
    assert(row_lateral_2200_speed(&r,1500.f,0.f,1.f,false,.01f)==200.f);
    assert(r.jog_cruise_rise_s==1.25f);
    assert(row_lateral_2200_speed(&r,1500.f,0.f,0.f,false,.01f)<200.f);
    assert(r.jog_cruise_rise_s==1.25f);
    r.jog_follow_hold=false;
    float prior=r.command;
    assert(row_lateral_2200_speed(&r,1500.f,0.f,1.f,false,.01f)<prior);
    assert(r.jog_cruise_rise_s<1.25f);
}
static void guided_cold_start(void) {
    range_on=feed_rate=true;physical_midline_mm=0.f;
    cold_boot(0,true);
    for (unsigned mode=0;mode<6;++mode) {
        memset(&jog_tracking,0,sizeof jog_tracking);
        memset(bus.snapshot_order,0,sizeof bus.snapshot_order);
        patrol.have_line=patrol.jog_cold_start=true; patrol.s=0.f;
        bus.od_ms=sim_ms;bus.od.x_mm=0.f;
        for (unsigned w=0;w<4;++w) bus.snapshot_order[w].ms=sim_ms;
        assert(!lateral_jog_wheels_follow());
        for (unsigned t=0;t<6;++t) {
            bus.od_ms+=20u;patrol.s+=1.f;
            if(mode==4)bus.od.x_mm+=.9f; /* too much measured forward motion */
            for (unsigned w=0;w<4;++w) {
                int order=(w==0 || w==3) ? -20 : 20;
                if (w==1 && mode==2) order=0;
                if (w==1 && mode>=3 && t>=3) order=-order;
                bus.snapshot_order[w].ms+=20u;
                bus.snapshot_order[w].area[order<0]+=(uint32_t)(abs(order)*20u*(unsigned)bus.c.wire_per_rpm);
                bus.applied[w]=order*bus.c.sign[w]*bus.c.wire_per_rpm;
                if ((w!=1 || mode!=1) && (mode!=5 || w<2)) bus.last_position[w]+=(int)lroundf(order*base_pos_per_rev(&bus)*20.f/60000.f);
            }
            bool following=lateral_jog_wheels_follow();
            if (t==5) assert(following==(mode==0 || mode==3)); /* zero net order also seen */
        }
    }
    for (unsigned mode=0;mode<3;++mode) {
        cold_boot(0,true);
        locked_wheel_mask=mode==1 ? (1u<<1) : 0x1eu;
        command("row220 jog ridge right 2200 rearover 10");
        assert(state==RUN && patrol.jog_cold_start);
        float peak_before_traction=0.f;
        uint32_t started=sim_ms;
        while (state==RUN && sim_ms-started<8000u) {
            advance(1);
            if (patrol.jog_cold_start) {
                peak_before_traction=fmaxf(peak_before_traction,patrol.command);
                assert(patrol.command<=100.01f && patrol.jog_cruise_rise_s==0.f);
            }
            /* Four wheels overcome static load only above 90 mm/s, which
               can never happen with the run 112141 stationary cap. */
            if (mode==2 && patrol.command>=90.f) locked_wheel_mask=0;
        }
        assert(peak_before_traction>=90.f);
        if (mode!=2) {
            assert(!strcmp(reason,"START NO TRACTION") && patrol.jog_cold_start);
            assert(sim_ms-jog_tracking.launch_ms>=1600u && sim_ms-jog_tracking.launch_ms<1650u);
            if (!mode) assert(peak_before_traction==100.f && fabsf(patrol.s)<.1f);
        }
        advance(600);
        assert(state==(mode==2 ? DONE : STOPPED) && bus.stop_confirmed);
        unsigned moves=nonzero_syncs;
        advance(400);assert(moves==nonzero_syncs);
    }
    locked_wheel_mask=0;physical_midline_mm=25.f;
    RowPatrol r; row_patrol_init(&r,-1,0);
    r.have_line=r.jog_cold_start=true;r.ridge_limit=ROW_CLEAR_CRUISE_MM_S;
    for (unsigned i=1;i<=60;++i) {
        float v=row_lateral_2200_speed(&r,2180.f,0.f,1.f,false,.01f);
        if (i==30) assert(fabsf(v-50.f)<.01f);
        if (i==60) assert(fabsf(v-100.f)<.01f);
    }
    for (unsigned i=0;i<60;++i) row_lateral_2200_speed(&r,2180.f,0.f,.6f,false,.01f);
    assert(fabsf(r.command-60.f)<.01f);
    for (unsigned i=0;i<60;++i) row_lateral_2200_speed(&r,0.f,0.f,1.f,false,.01f);
    assert(r.command==0.f);
}
static void guided_short_start(void) {
    range_on=feed_rate=true;physical_midline_mm=0.f;
    for (unsigned mode=0;mode<3;++mode) {
        cold_boot(0,true);
        audited_replies=0;audit_start_orders=true;
        memset(synced_order,0,sizeof synced_order);memset(expected_area,0,sizeof expected_area);
        locked_wheel_mask=mode==2 ? (1u<<3) : 0u;
        command(mode==1 ? "row220 jog ridge left 100" : "row220 jog ridge right 100");
        assert(state==RUN && patrol.jog_rolling_profile && patrol.jog_cold_start);
        advance(3000);audit_start_orders=false;
        assert(bus.stop_confirmed && audited_replies>12 && jog_traction_log.count>0);
        if (mode!=2) {
            assert(state==DONE && fabsf(patrol.s-100.f)<=6.f);
            const JogTractionWindow *last=&jog_traction_log.windows[jog_traction_log.count-1];
            assert(last->pass_mask==15u && last->body_ok);
        } else {
            assert(state==STOPPED && !strcmp(reason,"START NO TRACTION"));
            for (unsigned i=0;i<jog_traction_log.count;++i)
                assert(!(jog_traction_log.windows[i].pass_mask&(1u<<NAV_FR)));
        }
        command("row220 traction 0");assert(strstr(traction_reply,"JOGTRACK run="));
        command("row220 traction 16");assert(strstr(traction_reply,"END"));
    }
    cold_boot(0,true);locked_wheel_mask=(1u<<2)|(1u<<3)|(1u<<4);
    command("row220 jog ridge right 20");advance(2600);
    assert(state==STOPPED && !strcmp(reason,"START NO TRACTION") && bus.stop_confirmed);
    for(unsigned moving=0;moving<2;++moving) {
        cold_boot(0,true);locked_wheel_mask=moving?0:0x1eu;fixture_rpm_limit=4;
        command("row220 jog ridge right 100");
        advance(850);
        assert(state==RUN && patrol.jog_cold_start);
        float expected=patrol.slip_ratio*fmaxf(0.f,patrol.velocity)*patrol.forward_bias_scale;
        float optical=clamp(2.8f*(patrol.line_x-bus.od.x_mm),-85.f,85.f);
        assert(fabsf(row_forward_command-(expected+optical))<.15f);
        assert(moving ? patrol.velocity>10.f && patrol.velocity<20.f : row_forward_command==0.f);
        command("stop");advance(500);
    }
    fixture_rpm_limit=0;
    locked_wheel_mask=0;physical_midline_mm=25.f;
}
static void trace_single_face_clearance(void) {
    physical_midline_mm=0.f;range_on=feed_rate=true;cold_boot(0,true);
    command("row220 train begin 10");command("row220 train right 2200");
    assert(trace_leg.active);
    report_training_trace(sim_ms);assert(last_trace_valid&2u);
    alignment_fixture=3; /* Skewed, real zero front gap, rear still seen. */
    report_training_trace(sim_ms);
    assert((last_trace_valid&26u)==24u && last_trace_gaps[0]==0 && last_trace_gaps[1]>0);
    alignment_fixture=0;rear_range_age_ms=bus.nav.range_age_ms+1u;
    report_training_trace(sim_ms);
    assert((last_trace_valid&26u)==8u && last_trace_gaps[0]>0 && last_trace_gaps[1]==0);
    imu.sample.yaw_valid=false;report_training_trace(sim_ms);
    assert(!last_trace_valid && !last_trace_gaps[0] && !last_trace_gaps[1]);
    rear_range_age_ms=0;command("stop");advance(300);physical_midline_mm=25.f;
}
/* Replay the measured velocity at release in run 52910. The original
   12 -> 100 command step happened inside 100 ms while the wheels moved
   at only 6 mm/s. Enforce a bounded recovery on both travel directions. */
static void start_tracking_recovery(void) {
    for (int dir=-1;dir<=1;dir+=2) {
        RowPatrol r;
        row_patrol_init(&r,dir,1000);
        r.have_line=true;r.ridge_limit=ROW_CLEAR_CRUISE_MM_S;
        r.jog_start_s=.60f;r.velocity=16.f;
        for (unsigned i=0;i<100;++i) row_lateral_2200_speed(&r,2180.f,0.f,1.f,false,.01f);
        assert(r.command<=54.01f);
        for (unsigned i=0;i<10;++i) row_lateral_2200_speed(&r,2180.f,-1.57f,0.f,false,.01f);
        assert(r.command<.1f);
        r.velocity=6.f;
        for (unsigned i=0;i<10;++i) row_lateral_2200_speed(&r,2180.f,.03f,1.f,false,.01f);
        assert(r.command>=10.f && r.command<17.f);
        /* Run 25123: at 6 mm/s the wheel-following cap is 52. An early
           correction must reduce that cap even when nominal speed is 100. */
        const float factors[]={1.f,.8f,.6f};
        for (unsigned k=0;k<3;++k) {
            for (unsigned i=0;i<100;++i)
                row_lateral_2200_speed(&r,2180.f,0.f,factors[k],false,.01f);
            assert(fabsf(r.command-52.f*factors[k])<.01f);
        }
        for (unsigned i=0;i<100;++i)
            row_lateral_2200_speed(&r,0.f,0.f,.6f,false,.01f);
        assert(r.command==0.f);
    }
    range_on=feed_rate=sample_moving_ranges=true;
    ground_x=ground_yaw=physical_midline_mm=0; cold_boot(0,true);
    command("row220 train begin 10 yaw 0");assert(!training.active);
    command("row220 train begin 10 yaw 36000");assert(!training.active);
    command("row220 train begin 10 yaw 3380");assert(training.active && fabsf(training.yaw_deg-33.80f)<.01f);
    command("row220 train end");
    sample_moving_ranges=false;physical_midline_mm=25.f;
}
static void skewed_alignment_pair(void) {
    for (int failure=0;failure<5;++failure) {
        range_on=feed_rate=sample_moving_ranges=true;
        ground_x=ground_yaw=physical_midline_mm=0.f;
        cold_boot(0,true); command("row220 train begin 10 yaw 3435");
        command("row220 train right 2200");advance(100);
        assert(state==RUN && training.align==ALIGN_START);
        alignment_fixture=1;advance(20);
        assert(state==RUN && !strcmp(reason,"ALIGN WAIT PAIR") && !row_turn && !row_forward_command);
        if (failure==1) advance(300);
        else if (failure==2) {alignment_fixture=3;advance(20);}
        else if (failure==3) {alignment_fixture=4;advance(20);}
        else if (failure==4) {range_on=false;advance(20);}
        else {
            held_stamp=training.wait_stamp[1];alignment_fixture=2;advance(20);
            assert(state==RUN && !row_turn && !row_forward_command);
            alignment_fixture=0;advance(120);
            assert(state==RUN && !training.pair_wait_ms && !strcmp(reason,"ALIGN START"));
        }
        if (failure) {
            const char *expected[]={"","ALIGN PAIR TIMEOUT","ALIGN CLEARANCE","ALIGN WIDTH","ALIGN LASER LOST"};
            assert((state==STOPPED || state==STOPPING) && !strcmp(reason,expected[failure]));
        }
        command("stop");advance(500);alignment_fixture=0;range_on=true;
    }
    sample_moving_ranges=false;physical_midline_mm=25.f;
}
static void leading_wheels_only(void) {
    cold_boot(0,true);unsigned t=sim_ms;
    for (int dir=-1;dir<=1;dir+=2) {
        memset(&jog_tracking,0,sizeof jog_tracking);
        float lateral[4]; nav_mix(&bus.nav,0.f,100.f*dir/bus.lateral_scale,0.f,lateral);
        bus.od_ms=t;patrol.s=0.f;lateral_jog_wheels_follow();
        for (unsigned i=0;i<6;++i) {
            bus.od_ms+=20;t=bus.od_ms;
            for (unsigned w=0;w<4;++w) {
                bus.applied[w]=(int)lroundf(lateral[w]*bus.c.sign[w]*bus.c.wire_per_rpm);
                if (w!=NAV_RL) bus.last_position[w]+=(int)lroundf(lateral[w]*base_pos_per_rev(&bus)*20.f/60000.f);
            }
            lateral_jog_wheels_follow();
        }
        float rpm[4];memcpy(rpm,lateral,sizeof rpm);
        balance_rolling_start(rpm,dir*100.f,.2f,.01f,false);
        for (unsigned w=0;w<4;++w)
            if (w==NAV_RL) assert(rpm[w]==lateral[w]);
            else assert(fabsf(rpm[w])<fabsf(lateral[w]) && fabsf(rpm[w])>=.98f*fabsf(lateral[w]));
        memcpy(rpm,lateral,sizeof rpm);balance_rolling_start(rpm,dir*100.f,1.3f,.01f,false);
        assert(!memcmp(rpm,lateral,sizeof rpm));
    }
}
static void moving_skewed_pair(void) {
    range_on=feed_rate=true; physical_midline_mm=0.f;
    cold_boot(0,true);
    command("row220 jog ridge right 2200 rearover 10");
    assert(state==RUN && patrol.have_line);
    uint32_t t=sim_ms+1000u;
    NavRange rays[4]={{76.f,t-49u,NAV_HIT},{79.f,t-44u,NAV_HIT}},pair[4];
    assert(jog_range_pair(t,0.f,rays,pair));
    row_patrol_track_ridges(&patrol,&bus.nav,pair,t,1.f,0.f);
    uint32_t stamp=patrol.pair_ms;
    float old_s=patrol.pair_s;
    /* 90868: after 60 ms the same front is now aged 109; the latest rear
       is aged 7. Use the previous rear (5 ms skew) with its real stamp. */
    rays[1]=(NavRange){78.f,t+53u,NAV_HIT};
    patrol.s=3.f;patrol.command=52.f;patrol.velocity=1.f;
    for (unsigned k=0;k<4;++k) {
        uint32_t now=t+60u+k;
        assert(jog_range_pair(now,0.f,rays,pair));
        assert(pair[1].stamp_ms==t-44u && pair[0].stamp_ms==t-49u);
        assert(row_patrol_track_ridges(&patrol,&bus.nav,pair,now,1.f,1.f));
        RowNormalCorrection avoid={0};
        row_ridge_clearance(&patrol,&bus.nav,rays,now,0.f,0.f,0.f,0.f,2050.f,&avoid);
        assert(patrol.pair_ms==stamp && patrol.pair_s==old_s && !patrol.slip_sample_count);
    }
    /* With no stored usable exposure, a stopped/slow chassis holds zero
       until two distinct new readings. No self-refresh from repeated hits. */
    memset(&jog_faces,0,sizeof jog_faces);
    assert(!jog_range_pair(t+65u,0.f,rays,pair) && state==RUN && patrol.command==0.f);
    assert(!strcmp(reason,"RIDGE WAIT PAIR"));
    rays[0].stamp_ms=t+70u;
    assert(!jog_range_pair(t+72u,0.f,rays,pair) && state==RUN);
    rays[1].stamp_ms=t+73u;
    assert(jog_range_pair(t+75u,0.f,rays,pair) && !jog_faces.wait_ms);
    command("stop");advance(500);
    for (unsigned fail=0;fail<4;++fail) {
        cold_boot(0,true);
        command("row220 jog ridge right 2200 rearover 10");advance(180);
        assert(state==RUN);
        if (fail==0) alignment_fixture=3;  /* newest face too near, also skewed */
        if (fail==1) {alignment_fixture=1;rear_range_bias_mm=100.f;} /* width conflict */
        if (fail==2) {alignment_fixture=1;range_on=false;}
        if (fail==3) {
            alignment_fixture=1;memset(&jog_faces,0,sizeof jog_faces);
            patrol.command=200.f; /* no pair and not a low-speed recovery */
        }
        advance(450);
        assert(state==STOPPED && !strcmp(reason,fail==0?"RIDGE CLEARANCE":"RIDGE COVERAGE"));
        alignment_fixture=0;rear_range_bias_mm=0.f;range_on=true;
    }
    physical_midline_mm=25.f;
}
static void fast_jog_near_ridge_and_loss(void) {
    NavConfig cfg=nav_default_config();
    RowPatrol model={.have_line=true,.wall_width=400.f};
    for (unsigned near=NAV_FRONT;near<=NAV_REAR;++near) {
        /* 40 mm measured from the lens leaves 30 mm at the body.
           A second, wider fit must not overrule this fresh raw face. */
        NavRange ranges[4]={{85.f,1000,NAV_HIT},{85.f,1000,NAV_HIT}};
        ranges[near].mm=40.f;
        float sign=near==NAV_FRONT ? 1.f : -1.f;
        RowNormalCorrection away={0};
        assert(row_ridge_clearance(&model,&cfg,ranges,1000,0,0,0,0,265,&away)==1.f);
        assert(away.avoid_mm*sign<0.f);
        model.jog_cold_start=true;
        /* The opposite centre error and zero lateral budget must not cancel
           an actual close face. Mirror the fixture for both bumpers. */
        away.center_mm=40.f*sign;
        float escape=rolling_normal_target(&model,away,0.f,.01f);
        assert(escape*sign<-4.8f && fabsf(escape-clamp(2.8f*away.avoid_mm,-85.f,85.f))<.01f);
        assert(row_ridge_clearance(&model,&cfg,ranges,1000,0,0,0,80.f*sign,265,&away)==0.f);
        assert(row_ridge_clearance(&model,&cfg,ranges,1000,0,0,0,-80.f*sign,265,&away)==1.f);
        float rotating=row_ridge_clearance(&model,&cfg,ranges,1000,0,2,10,0,265,&away);
        assert(rotating>0.f && rotating<1.f);
        ranges[near].mm=20.f;
        assert(row_ridge_clearance(&model,&cfg,ranges,1000,0,0,0,0,265,&away)==0.f);
    }
    for (int side=-1;side<=1;side+=2) {
        physical_midline_mm=(float)side*66.f; /* nearest face 9 mm from the body */
        range_on=true; cold_boot(0,true);
        unsigned before=nonzero_syncs;
        command("row220 jog ridge right 2200");
        advance(150);
        assert(state==READY && strstr(jog_reply,"REFUSED ridge clearance") && nonzero_syncs==before);
    }
    physical_midline_mm=0.f;
    /* An apparent widening at the front cannot invalidate a close rear
       face. Reopening the range does not rearm this departure. */
    cold_boot(0,true);
    command("row220 jog ridge right 2200 rearover 10");advance(450);
    rear_range_bias_mm=-68.f;advance(450);
    assert(state==STOPPED && bus.stop_confirmed && !strcmp(reason,"RIDGE CLEARANCE"));
    rear_range_bias_mm=0;advance(300);
    assert(state==STOPPED);
    cold_boot(0,true);
    command("row220 jog ridge right 2200 rearover 10");
    uint32_t started=sim_ms;
    while (patrol.command<465.f && sim_ms-started<3000u) advance(1);
    assert(state==RUN && patrol.command>=465.f);
    assert(patrol.optical_rate_valid);
    float at_loss=patrol.s;
    rear_range_age_ms=400;advance(500);
    assert(state==STOPPED && bus.stop_confirmed && !strcmp(reason,"RIDGE COVERAGE"));
    assert(!wheel[1] && !wheel[2] && !wheel[3] && !wheel[4]);
    assert(patrol.s-at_loss<230.f);
    rear_range_age_ms=0;advance(400);
    assert(state==STOPPED && !strcmp(reason,"RIDGE COVERAGE"));
    range_on=true; physical_midline_mm=25.f;
}
static void strict_heading_at_departure_and_in_motion(void) {
    physical_midline_mm=0.f;range_on=true;feed_rate=false;
    cold_boot(0,true); unsigned before=nonzero_syncs;
    command("row220 jog ridge right 2200 rearover 10");
    assert(state==READY && nonzero_syncs==before && strstr(jog_reply,"REFUSED"));
    /* Two independent timestamped angle frames also provide a rate. */
    motion_frame(0x53,simulated_yaw,180.f,sim_ms-50);
    motion_frame(0x53,simulated_yaw,180.f,sim_ms);
    command("row220 jog ridge right 2200 rearover 10");
    assert(state==RUN); advance(300); imu_on=false; advance(600);
    assert(state==STOPPED && bus.stop_confirmed && !strcmp(reason,"IMU"));
    imu_on=true;feed_rate=true;
    for (int side=-1; side<=1; side+=2) {
        cold_boot(0,true);command("row220 jog ridge right 2200 rearover 10");advance(450);
        assert(state==RUN);
        simulated_yaw+=side*2.1f;advance(500);
        assert(state==STOPPED && bus.stop_confirmed && !strcmp(reason,"YAW LIMIT"));
        simulated_yaw-=side*2.1f;advance(300);
        assert(state==STOPPED);
    }
    physical_midline_mm=25.f;
}
static void adaptive_heading_recovery(void) {
    physical_midline_mm=0.f;range_on=feed_rate=true;
    for (unsigned scenario=0;scenario<5;++scenario) {
        rear_range_bias_mm=0.f;rear_range_age_ms=0;
        cold_boot(0,true);
        command("row220 train begin 10 adaptive");
        command("row220 train right 3000 speed 550");
        assert(state==RUN && patrol.jog_adaptive);
        await_s(200.f);
        assert(!patrol.jog_cold_start);
        const float reference=yaw0;
        simulated_yaw=reference-(scenario==1?3.05f:2.13f);
        if (scenario==0 || scenario==2) {
            /* At the 3-degree projected envelope, the front is still clear
               of the static collision margin but short of the recovery buffer. */
            NavRange pair[4];float gaps[2];
            rows_laser_snapshot(pair);
            assert(train_observation(pair,sim_ms,3.f,jog_rear_overhang_mm,gaps)==PAIR_GOOD);
            float ca=cosf(3.f*.01745329252f);
            float delta=((scenario==0?37.f:28.f)-gaps[NAV_FRONT])/ca;
            physical_midline_mm+=delta;
            rear_range_bias_mm+=delta+(scenario==0?(62.f-gaps[NAV_REAR])/ca:0.f);
        }
        if (scenario==4) rear_range_age_ms=400;
        advance(210);
        if (scenario==0 || scenario==3) {
            assert(state==RUN && patrol.jog_yaw_crawl && patrol.command<=40.1f);
            assert(training_peak_yaw>=2.12f && training_peak_yaw<3.f);
            if (scenario==0) {
                simulated_yaw=reference+0.2f;advance(450);
                assert(state==RUN && !patrol.jog_yaw_crawl && !patrol.jog_yaw_recovery_ms);
                assert(patrol.command>40.f && training_peak_yaw>=2.12f);
                command("stop");advance(350);
            } else {
                advance(850);
                assert(state==STOPPED && bus.stop_confirmed && !strcmp(reason,"YAW RECOVERY"));
            }
        } else {
            advance(350);
            assert(state==STOPPED && bus.stop_confirmed);
            assert(!strcmp(reason,scenario==1?"YAW LIMIT":scenario==2?"RIDGE CLEARANCE":"RIDGE COVERAGE"));
        }
        simulated_yaw=reference;
        physical_midline_mm=0.f;
    }
    rear_range_bias_mm=0.f;rear_range_age_ms=0;physical_midline_mm=25.f;
}
static void adaptive_start_rate_pulse(void) {
    physical_midline_mm=0.f;range_on=feed_rate=true;
    for (unsigned scenario=0;scenario<4;++scenario) {
        rear_range_bias_mm=0.f;fixture_yaw_rate=0.f;
        cold_boot(0,true);
        command("row220 train begin 10 adaptive");
        command("row220 train right 3000 speed 100");
        await_s(scenario==2?150.f:85.f);
        assert(!patrol.jog_cold_start && fabsf(patrol.velocity)<=110.f);
        float reference=yaw0;
        if (scenario==3) {
            NavRange pair[4];float gaps[2];
            rows_laser_snapshot(pair);
            assert(train_observation(pair,sim_ms,3.f,jog_rear_overhang_mm,gaps)==PAIR_GOOD);
            float delta=(28.f-gaps[NAV_FRONT])/cosf(3.f*.01745329252f);
            physical_midline_mm+=delta;
            rear_range_bias_mm+=delta;
        }
        simulated_yaw=reference-.18f;
        fixture_yaw_rate=scenario==1?20.f:9.7f;
        advance(210);
        assert(state==RUN && patrol.jog_yaw_crawl==(scenario==0));
        if (!scenario) {
            assert(patrol.command>=20.f && patrol.command<=40.f && patrol.s<120.f);
            fixture_yaw_rate=0.f;simulated_yaw=reference;
            advance(260);
            assert(state==RUN && !patrol.jog_yaw_crawl && patrol.command>40.f);
        } else assert(patrol.command<4.f);
        fixture_yaw_rate=0.f;simulated_yaw=reference;
        command("stop");advance(400);
        assert(state==STOPPED && bus.stop_confirmed);
        physical_midline_mm=0.f;
    }
    rear_range_bias_mm=0.f;physical_midline_mm=25.f;
}
static void cold_center_budget(void) {
    RowPatrol r={.jog_cold_start=true};
    for(int sign=-1;sign<=1;sign+=2) {
        /* Replay the 200 ms command from 3132495876 without a close face. */
        RowNormalCorrection normal={sign*19.f/2.8f,0.f};
        float u=rolling_normal_target(&r,normal,24.f,.01f);
        assert(fabsf(u-sign*4.8f)<.001f);
        float rpm[4];nav_mix(&bus.nav,u,-24.f,0.f,rpm);
        for (unsigned i=0;i<4;++i) assert(fabsf(rpm[i])>4.8f);
        assert(rolling_normal_target(&r,normal,0.f,.01f)==0.f);
        r.jog_cold_start=false;
        float last=4.8f;
        for(unsigned i=0;i<33;++i) {
            float next=sign*rolling_normal_target(&r,normal,24.f,.01f);
            assert(next>=last-.001f && next-last<.68f);last=next;
        }
        assert(fabsf(last-19.f)<.001f);
        r.jog_cold_start=true;
    }
    r.jog_cold_start=false;r.jog_adaptive=true;r.jog_center_release=1.f;
    RowNormalCorrection ordinary={20.f,0.f};
    assert(rolling_normal_target(&r,ordinary,50.f,.01f)==20.f);
    ordinary.avoid_mm=-30.f;
    assert(rolling_normal_target(&r,ordinary,50.f,.01f)<-80.f);
}
static void jog_correction_and_stall(void) {
    app_init();
    advance(200);

    /* Early correction on a valid pair and both signs, before either face is critical. */
    NavConfig cfg=nav_default_config();
    for (int side=-1;side<=1;side+=2) {
        RowPatrol row;
        row_patrol_init(&row,side,0);
        row.jog_recenter=true;
        NavRange ranges[4]={{200.f+22.f*side-cfg.sensor_offset[NAV_FRONT],0,NAV_HIT},
                            {200.f-22.f*side-cfg.sensor_offset[NAV_REAR],0,NAV_HIT}};
        for (unsigned sample=1;sample<=4;++sample) {
            uint32_t now=50u*sample;
            ranges[NAV_FRONT].stamp_ms=ranges[NAV_REAR].stamp_ms=now;
            assert(row_ridge_recenter(&row,&cfg,ranges,now,0.f,0.f,.01f));
        }
        assert(row.recenter_dir==side && row.recenter_angle*side>0.f);

        /* The newest pair returns to center before the three-pair median. */
        float previous_angle=fabsf(row.recenter_angle);
        ranges[NAV_FRONT]=(NavRange){200.f-cfg.sensor_offset[NAV_FRONT],250,NAV_HIT};
        ranges[NAV_REAR]=(NavRange){200.f-cfg.sensor_offset[NAV_REAR],250,NAV_HIT};
        assert(row_ridge_recenter(&row,&cfg,ranges,250,0.f,0.f,.01f));
        assert(row.recenter_dir==side && row.recenter_target==0.f);
        assert(fabsf(row.recenter_angle)<previous_angle);
    }

    /* Replay the combination that brought two orders to zero in jog 184008. */
    for (int side=-1;side<=1;side+=2) {
        float rpm[4],left=side*20.f,yaw=side*4.5f;
        float turn=cap_jog_turn(-side*6.f,0.f,left,yaw,.60f);
        mix_lateral_command(0.f,left,yaw,turn,rpm);
        for (unsigned i=0;i<4;++i) assert(fabsf(rpm[i])>1.5f);
        turn=cap_jog_turn(-side*4.f,13.f,side*65.f,side*8.f,.45f);
        mix_lateral_command(13.f,side*65.f,side*8.f,turn,rpm);
        for (unsigned i=0;i<4;++i) assert(fabsf(rpm[i])>=8.f);
    }
    RowPatrol row;
    row_patrol_init(&row,-1,0);
    row.ridge_limit=ROW_CLEAR_CRUISE_MM_S;
    for (unsigned i=0;i<250;++i) row_heading_jog_speed(&row,2000.f,4.5f,100.f,.01f);
    assert(row.command<40.f);
    row.jog_heading_room=true;
    for (unsigned i=0;i<70;++i) row_heading_jog_speed(&row,2000.f,4.5f,100.f,.01f);
    assert(fabsf(row.command-95.f)<.01f);

    /* Software-layer stall/recovery protection stays disabled so a loaded wheel
       keeps full drive torque and completes the jog once freed. */
    physical_midline_mm=0.f;
    loaded_wheel=4u;
    unsigned previous_stops=stop_requests;
    command("row220 jog right 2400 rearover 10");
    assert(state==RUN);
    uint32_t run=patrol.run_id;
    await_s(400.f);
    assert(!jog_load.stalled_id);
    locked_wheel_mask=1u<<loaded_wheel;
    wheel[loaded_wheel]=0;
    for (unsigned i=0;i<75u;++i) advance(20);
    assert(state==RUN && !jog_load.stalled_id && jog_recovery.phase==JOG_RECOVERY_IDLE &&
           bus.mode==BASE_CYCLE && stop_requests==previous_stops && fabsf(row_left_command)>95.f);
    float blocked_s=patrol.s;
    locked_wheel_mask=0; loaded_wheel=0;
    await_s(blocked_s+80.f);
    assert(patrol.run_id==run && stop_requests==previous_stops);
    command("stop"); advance(400);
    assert(state==STOPPED && bus.stop_confirmed);

    /* Recreate jog 2620661285: 62/85 mm flank readings and 4.5 degrees
       of yaw after the first few centimetres of travel. */
    physical_midline_mm=-23.f;
    rear_range_bias_mm=-23.f;
    command("row220 jog left 2400 rearover 10");
    assert(state==RUN);
    await_s(22.f);
    locked_wheel_mask=0x1eu;
    memset(wheel,0,sizeof wheel);
    simulated_yaw+=4.5f;
    advance(350);
    assert(state==RUN && patrol.s<100.f && patrol.jog_heading_room);
    assert(fabsf(row_left_command-95.f)<.1f);

    rear_range_age_ms=250;
    advance(250);
    assert(state==RUN && !patrol.jog_heading_room && row_left_command<50.f);
    rear_range_age_ms=0;
    advance(350);
    assert(state==RUN && patrol.jog_heading_room && !jog_load.stalled_id);
    rear_range_age_ms=250;
    advance(2000);
    assert(state==RUN && jog_recovery.phase==JOG_RECOVERY_IDLE && !jog_load.stalled_id &&
           bus.mode==BASE_CYCLE && fabsf(row_left_command)>1.f);
    rear_range_age_ms=0;

    /* A real drive-protection flag still bypasses the retry state. */
    protected_mask=1u<<4;
    advance(800);
    assert(state==STOPPED && bus.stop_confirmed && bus.fault && !strcmp(reason,"CAN"));
    assert(bus.first_fault.cause==BASE_ERR_DRIVE_FLAGS);
    protected_mask=0;
    simulated_yaw-=4.5f;
    physical_midline_mm=0.f;
    rear_range_bias_mm=0.f;
    locked_wheel_mask=0;
}

static void manual_jog_startup(bool guided) {
    range_on=feed_rate=true;
    physical_midline_mm=0.f;
    assert(jog_launch_envelope(0)==0.f);
    assert(fabsf(jog_launch_envelope(ROW_MANUAL_JOG_LAUNCH_MS/2)-.5f*(float)ROW_MANUAL_JOG_LAUNCH_MM_S)<.05f);
    assert(jog_launch_envelope(ROW_MANUAL_JOG_LAUNCH_MS)==(float)ROW_MANUAL_JOG_LAUNCH_MM_S &&
           jog_launch_envelope(1800)==(float)ROW_MANUAL_JOG_LAUNCH_MM_S);
    for (int direction=-1;direction<=1;direction+=2) {
        cold_boot(0,true);
        /* The rear motor with the wrong sign must keep the ordinary jog off
           its cruise ramp even while the other three turn. */
        unsigned rear_id=bus.c.id[NAV_RL];
        reversed_wheel_mask=(uint8_t)(1u<<rear_id);
        launch_accel_mask=0;
        if (guided) command(direction<0 ? "row220 jog ridge right 900 rearover 10" : "row220 jog ridge left 900 rearover 10");
        else command(direction<0 ? "row220 jog right 900" : "row220 jog left 900");
        assert(state==RUN && patrol.jog_rolling_profile==guided && patrol.jog_manual_launch && patrol.jog_cold_start);
        for (unsigned i=0;i<85u;++i) {
            advance(10);
            assert(state==RUN && patrol.jog_cold_start && patrol.command<=(float)ROW_MANUAL_JOG_LAUNCH_MM_S+.01f);
            assert(fabsf(row_turn)<=12.01f);
            if (jog_tracking.launch_ms)
                assert(patrol.command<=jog_launch_envelope(sim_ms-jog_tracking.launch_ms)+.01f);
        }
        assert(bus.batch_accel==BASE_X_ACCEL_LAUNCH);
        assert(launch_accel_mask==0x1eu);
        assert(jog_tracking.launch_good_windows==0u && !strcmp(reason,"START FOLLOW"));

        /* High 4800 mA heavy-load launch current must NOT falsely trigger JOGSTALL. */
        bus.speed_mask=15u; bus.speed_rpm[2]=0.f; bus.speed_ms[2]=sim_ms;
        jog_check_stall(2u,4800u,sim_ms);
        jog_check_stall(2u,4800u,sim_ms+700u);
        assert(!jog_load.stalled_id);
        assert(cap_lateral_turn(18.f,0.f,-6.0f)>=12.f);

        reversed_wheel_mask=0;
        memcpy(wheel,staged,sizeof wheel);
        for (unsigned i=0;i<110u && patrol.command<=185.f;++i) {
            float previous=patrol.command;
            advance(10);
            assert(state==RUN && patrol.command-previous<=3.81f);
            if (sim_ms-jog_tracking.launch_ms>=ROW_MANUAL_JOG_LAUNCH_MS+10u && !strcmp(reason,"START RAMP"))
                assert(patrol.command-previous<=2.61f);
        }
        assert(patrol.command>185.f && jog_tracking.launch_good_windows>=2u && !patrol.jog_cold_start);
        assert(!jog_tracking.launch_released && patrol.s<180.f);

        /* Regression: a rear wheel drops out again before the startup window ends. */
        float previous_limit=jog_tracking.launch_limit;
        reversed_wheel_mask=(uint8_t)(1u<<rear_id);
        wheel[rear_id]=-staged[rear_id];
        advance(150);
        assert(state==RUN && !jog_tracking.launch_released && !strcmp(reason,"START FOLLOW"));
        assert(jog_tracking.launch_limit<previous_limit && patrol.command<=(float)ROW_MANUAL_JOG_LAUNCH_MM_S+.01f);
        reversed_wheel_mask=0;
        memcpy(wheel,staged,sizeof wheel);

        await_s(220.f);
        assert(jog_tracking.launch_released && bus.batch_accel==BASE_X_ACCEL_CRUISE);
        advance(7000);
        assert(state==DONE && bus.stop_confirmed && fabsf(patrol.s-900.f)<=6.f);
    }
}

static void manual_jog_holds_ramp_for_late_wheel(void) {
    range_on=feed_rate=true;
    physical_midline_mm=0.f;
    cold_boot(0,true);
    unsigned rear_id=bus.c.id[NAV_RL];
    reversed_wheel_mask=(uint8_t)(1u<<rear_id);
    command("row220 jog right 900");
    advance(2250);
    assert(state==RUN && patrol.jog_cold_start && !jog_tracking.launch_released);
    assert(!strcmp(reason,"START FOLLOW") && patrol.command<=(float)ROW_MANUAL_JOG_LAUNCH_MM_S+.01f);
    assert(bus.batch_accel==BASE_X_ACCEL_LAUNCH);

    for (unsigned w=0;w<NAV_WHEEL_COUNT;++w) {
        bus.speed_ms[w]=sim_ms;
        bus.applied[w]=200;
        bus.speed_rpm[w]=20.f*bus.c.sign[w];
    }
    assert(jog_wheels_track(sim_ms,6.f,4.f));
    bus.speed_rpm[NAV_FL]=65.f*bus.c.sign[NAV_FL];
    assert(!jog_wheels_track(sim_ms,6.f,4.f));
    reversed_wheel_mask=0;
    command("stop");
    advance(500);
    assert(state==STOPPED && bus.stop_confirmed);
}
static void x_firmware_boot_sync_and_config(void) {
    /* Verify Emm->X boot sync and replacement of the old high-gain X profile. */
    init_sim_x_tune(true);
    for (int i=1;i<=4;++i) sim_fw_x[i]=false;
    fw_switch_count=fw_cfg_writes=fw_pid_writes=fw_stiff_writes=0;
    unsigned prev_syncs=nonzero_syncs;
    app_init();
    advance(2);
    assert(fw_sync.id && !fw_sync_ready());
    command("row220 jog right 100");
    assert(state==READY && nonzero_syncs==prev_syncs);
    advance(1500);
    assert(!fw_sync.id && fw_sync.verified_mask==0x0Fu && fw_switch_count==4u);
    assert(fw_cfg_writes==4u && fw_pid_writes==4u && fw_stiff_writes==4u);
    for (int i=1;i<=4;++i) {
        assert(sim_fw_x[i] && sim_x_stiff[i]==X_TUNE_STIFF);
        assert(sim_x_cfg[i][25]==X_TUNE_STALL_GUARD);
        assert(256u*sim_x_cfg[i][14]+sim_x_cfg[i][15]==X_TUNE_MAX_MA);
        assert(256u*sim_x_cfg[i][26]+sim_x_cfg[i][27]==X_TUNE_STALL_RPM);
        assert(256u*sim_x_cfg[i][28]+sim_x_cfg[i][29]==X_TUNE_STALL_MA);
        assert(256u*sim_x_cfg[i][30]+sim_x_cfg[i][31]==X_TUNE_STALL_MS);
        assert(fw_be32(&sim_x_pid[i][8])==X_TUNE_VKP && fw_be32(&sim_x_pid[i][12])==X_TUNE_VKI);
    }
    advance(120);
    command("row220 jog right 100");
    assert(state==RUN);
    advance(2500);
    assert(state==DONE && bus.stop_confirmed);

    /* Already in X & already tuned: zero 0xD5/0x48/0x4A/0x4B writes. */
    fw_switch_count=fw_cfg_writes=fw_pid_writes=fw_stiff_writes=0;
    cold_boot(0,true);
    assert(fw_sync.verified_mask==0x0Fu && !fw_switch_count &&
           !fw_cfg_writes && !fw_pid_writes && !fw_stiff_writes);

    /* EmmTurbo on ID 1 (0x1A bit1=0, 0x42=31B 0x21) triggers 0xD5 switch -> X + tune. */
    sim_fw_x[1]=true;
    sim_fw_turbo[1]=true;
    fw_switch_count=fw_cfg_writes=fw_pid_writes=fw_stiff_writes=0;
    app_init();
    advance(500);
    assert(!fw_sync.id && fw_sync.verified_mask==0x0Fu && fw_switch_count==1u && !sim_fw_turbo[1]);
    assert(sim_x_cfg[1][25]==X_TUNE_STALL_GUARD && 256u*sim_x_cfg[1][14]+sim_x_cfg[1][15]==X_TUNE_MAX_MA);

    /* Single-wheel console command switches/tunes ID 1 cleanly without touching ID 2..4. */
    sim_fw_turbo[1]=true;
    fw_switch_count=0;
    command("row220 fw x 1");
    advance(500);
    assert(!fw_sync.id && fw_sync.verified_mask==0x0Fu && fw_switch_count==1u && !sim_fw_turbo[1]);
    memset(sim_fw_turbo,0,sizeof sim_fw_turbo);

    /* X 35-byte 0x42/0x48 stall-off + 0x45 torque verify roundtrip. */
    static const uint8_t sample_x[35]={
        0x25,0x18,0,1,1,2,2,0,0x10,1,0,0,4,0xb0,0x13,0x88,
        0x0b,0xb8,3,0xe8,5,7,0,1,0,1,0,8,0x08,0x98,0x07,0xd0,0,8,0x6b
    };
    config_id=1;
    memcpy(config_bytes,sample_x,sizeof sample_x);
    config_reads=config_frames=0;
    command("row220 stall-off 1"); advance(1000);
    assert(strstr(config_result,"result=VERIFIED") && config_reads==2 && config_frames==5);
    config_id=0;
    torque_target=4500; torque_changed=0;
    for (unsigned id=1;id<=4;++id) torque_limit[id]=id==2 ? 4500 : 3000;
    command("row220 torque 4500"); advance(1000);
    assert(strstr(torque_summary,"DONE ma=4500 ok=1") && torque_changed==0x1au);
    torque_target=0; config_id=0; memset(config_bytes,0,sizeof config_bytes);
}

static void x42_profile_readback(void) {
    init_sim_x_tune(false);
    fw_put_be32(&sim_x_pid[1][8],15600u);
    sim_x_stiff[4]=1560u;
    ignore_fw_pid_mask=1u<<1;
    ignore_fw_stiff_mask=1u<<4;
    app_init();
    advance(600);
    /* Both drives ACKed writes, but each still reports its old setting. */
    assert(fw_sync.verified_mask==0x06u && !fw_sync_ready());
    unsigned before=nonzero_syncs;
    command("row220 jog right 100");
    assert(state==READY && nonzero_syncs==before);

    ignore_fw_pid_mask=ignore_fw_stiff_mask=0;
    advance(1100);
    assert(fw_sync_ready() && fw_be32(&sim_x_pid[1][8])==X_TUNE_VKP && sim_x_stiff[4]==X_TUNE_STIFF);
}

static void drive_ack_mode_sync(void) {
    init_sim_x_tune(false);
    sim_x_cfg[1][CFG_X_ACK_MODE]=0; /* Reads respond, but F3/F6/FE do not. */
    sim_x_cfg[2][CFG_X_ACK_MODE]=3; /* Already acknowledges receipt. */
    sim_x_cfg[1][10]=1;             /* Preserve auto screen-off. */
    fw_cfg_writes=0;
    drop_fw_cfg_ack=true;
    ignore_fw_cfg_write=true;
    app_init();
    advance(600);
    assert(fw_sync.verified_mask==0x0eu && !fw_sync_ready() && fw_cfg_writes==1u);
    unsigned before=nonzero_syncs;
    command("row220 jog right 100");
    assert(state==READY && nonzero_syncs==before);

    ignore_fw_cfg_write=false;
    bus.idle_waiting=true; /* A previous idle probe failed to return. */
    command("row220 fw x 1");
    advance(600);
    assert(fw_sync_ready() && fw_cfg_writes==2u && sim_x_cfg[1][10]==1u);
    assert(sim_x_cfg[1][CFG_X_ACK_MODE]==CFG_ACK_RECEIVE && sim_x_cfg[2][CFG_X_ACK_MODE]==3u);
    drop_fw_cfg_ack=false;

    sim_emm_ack_mode[1]=2; /* Completion-only also lacks receipt ACKs. */
    command("row220 fw emm");
    advance(900);
    assert(!bus.c.x_firmware && fw_sync_ready() && fw_cfg_writes==3u);
    assert(sim_emm_ack_mode[1]==CFG_ACK_RECEIVE);
    command("row220 jog right 100");
    assert(state==RUN);
    advance(2500);
    assert(state==DONE && bus.stop_confirmed && nonzero_syncs>before);
}

static void r31_61_laser_and_yaw_guards(void) {
    /* 1) Background fw_sync retries even in STOPPED and row220 can reports ROWFWSYNC. */
    init_sim_x_tune(false);
    simulated_yaw=0.f;
    cold_boot(0,true);
    state=STOPPED;
    fw_sync.verified_mask=0x0Eu;
    fw_sync.last_attempt_ms=sim_ms-1200u;
    advance(1200);
    assert(fw_sync_ready());
    fw_sync_reply[0]=0;
    command("row220 can");
    assert(strstr(fw_sync_reply,"ROWFWSYNC ready=1 target=X active=0 verified=0xF"));

    /* 2) Always-on laser guard when have_line == false at launch, plus mid-run acquisition. */
    range_on=true;
    custom_lasers=true;
    memset(custom_rays,0,sizeof custom_rays);
    custom_rays[NAV_FRONT]=(NavRange){3.f,sim_ms,NAV_HIT};
    custom_rays[NAV_REAR]=(NavRange){97.f,sim_ms,NAV_HIT};
    command("row220 jog right 500");
    assert(state==RUN && !patrol.have_line);
    for (unsigned i=0;i<15;++i) {
        custom_rays[NAV_FRONT].stamp_ms=sim_ms;
        custom_rays[NAV_REAR].stamp_ms=sim_ms;
        advance(20);
        if (patrol.pose_valid && row_forward_command<-30.f) break;
    }
    assert(state==RUN && patrol.pose_valid && row_forward_command<-30.f);
    custom_lasers=false;
    physical_midline_mm=0.f;
    advance(40);
    assert(state==RUN && patrol.have_line);

    /* 3) Yaw deadlock escape: |yaw| >= 4.5 deg with along == 0 uncaps rotation >= 16 deg/s. */
    simulated_yaw=-6.5f;
    advance(20);
    assert(state==RUN && fabsf(row_turn)>=16.f);
    simulated_yaw=0.f;

    /* 4) Side obstacle stop: NAV_RIGHT < 100 mm aborts right jog cleanly. */
    custom_lasers=true;
    custom_rays[NAV_FRONT]=(NavRange){85.f,sim_ms,NAV_HIT};
    custom_rays[NAV_REAR]=(NavRange){85.f,sim_ms,NAV_HIT};
    custom_rays[NAV_RIGHT]=(NavRange){80.f,sim_ms,NAV_HIT};
    advance(500);
    assert(state==STOPPED && bus.stop_confirmed && !strcmp(reason,"SIDE OBSTACLE"));
    custom_lasers=false;
}

static void r31_62_ridge_center_smooth_stop(void) {
    /* 1) ROW220 RW_SCOUT centers on wide offset without 40% speed dipping. */
    init_sim_x_tune(false);
    simulated_yaw=0.f; feed_rate=true; physical_midline_mm=32.f;
    range_on=true; at_home=true; park_fails=false;
    cold_boot(0,true);
    command("row220 left");
    advance(120);
    assert(request(V_ROW_READY,0,0,0)==RW_ACCEPTED);
    await_s(120.f);
    for (unsigned i=0;i<30 && row_forward_command<=0.f;++i) advance(20);
    assert(state==RUN && patrol.center_hold && row_forward_command>0.f);
    assert(patrol.recenter_fraction>=0.90f && bus.od.x_mm>0.f);
    command("stop");
    advance(450);
    assert(state==STOPPED && bus.stop_confirmed);

    /* 2) Leaf-immune flank guard: 20 ms glitch ignored, >=60 ms close ridge pushes;
          dual-laser loss mid-run keeps moving smoothly under IMU lock. */
    physical_midline_mm=0.f;
    cold_boot(0,true);
    command("row220 left");
    advance(120);
    assert(request(V_ROW_READY,0,0,0)==RW_ACCEPTED);
    await_s(120.f);
    custom_lasers=true;
    memset(custom_rays,0,sizeof custom_rays);
    custom_rays[NAV_FRONT]=(NavRange){10.f,sim_ms,NAV_HIT};
    custom_rays[NAV_REAR]=(NavRange){120.f,sim_ms,NAV_HIT};
    advance(20);
    assert(state==RUN && row_forward_command==0.f);
    for (unsigned i=0;i<5;++i) {
        custom_rays[NAV_FRONT]=(NavRange){18.f,sim_ms,NAV_HIT};
        custom_rays[NAV_REAR]=(NavRange){120.f,sim_ms,NAV_HIT};
        advance(20);
    }
    assert(state==RUN && row_forward_command<-15.f);
    custom_lasers=false; range_on=false;
    advance(2500);
    assert(state==RUN && patrol.phase==RW_SCOUT &&
           patrol.command>0.f && patrol.command<=ROW_SCOUT_MM_S+1.f &&
           (wheel[1] || wheel[2] || wheel[3] || wheel[4]));
    command("stop");
    advance(450);
    range_on=true;

    /* 3) Overspeed wheel is damped individually without boosting the other three; velocity PI stays bounded. */
    reset_wheel_smoother();
    mission=BASE_JOG; patrol.phase=RW_SCOUT; jog_end_coast=false; patrol.fine_since=0;
    memset(&bus,0,sizeof bus);
    bus.speed_mask=15u; bus.c.fresh_ms=200u;
    bus.speed_rpm[0]=40.f; bus.speed_rpm[1]=-40.f; bus.speed_rpm[2]=-40.f; bus.speed_rpm[3]=70.f;
    for (unsigned i=0;i<35u;++i) {
        float r[4]={40.f,-40.f,-40.f,40.f};
        apply_lateral_wheel_guard(r,-1,.02f,120u);
        if (i==34u) {
            assert(r[3]<40.f && fabsf(r[0]-40.f)<0.1f &&
                   fabsf(r[1]+40.f)<0.1f && fabsf(r[2]+40.f)<0.1f);
        }
    }
    reset_wheel_smoother();
    patrol.velocity=165.f;
    float vtrim=0.f;
    for (unsigned i=0;i<25u;++i) vtrim=cruise_velocity_trim(200.f,1000.f,0.f,true,.02f);
    assert(vtrim>5.f && vtrim<=24.01f);
    assert(cruise_velocity_trim(200.f,1000.f,0.f,false,.02f)==0.f);
    assert(cruise_vel_i<20.8f);
    reset_wheel_smoother();

    /* 4) High-response RW_APPROACH stop (BASE_X_ACCEL_BRAKE) and crisp <=1.2 s V_ROW_FINE. */
    physical_midline_mm=10.f;
    cold_boot(0,true);
    advance(300);
    command("row220 jog pick ridge left 2400 rearover 10");
    advance(120);
    assert(request(V_ROW_READY_RIGHT,0,0,0)==RW_ACCEPTED);
    await_s(100.f);
    VisionPacket plan={.op=V_ROW_JOG_PLAN,.job=patrol.run_id,.seq=1,
                       .xyz={400,0,(int16_t)(400-lroundf(patrol.s))}};
    eth_packet(&plan,sim_ms,sim_ms);
    assert(receipt.status==RW_ACCEPTED);
    advance(20);
    assert(patrol.phase==RW_APPROACH && bus.c.x_accel==BASE_X_ACCEL_BRAKE);
    for (unsigned i=0;i<150u && patrol.phase==RW_APPROACH;++i) advance(20);
    assert(patrol.phase==RW_STATION && patrol.resting && fabsf(patrol.s-400.f)<=4.f);
    advance(120);
    uint32_t t0=sim_ms;
    int goal=(int)lroundf(patrol.s)+18;
    assert(servo_request_at(V_ROW_FINE,goal,sim_ms,0)==RW_ACCEPTED);
    advance(20);
    assert(bus.c.x_accel==BASE_X_ACCEL_BRAKE);
    for (unsigned i=0;i<60u && patrol.fine_since;++i) advance(20);
    assert(patrol.phase==RW_STATION && patrol.resting &&
           sim_ms-t0<=1200u && fabsf(patrol.s-(float)goal)<=3.5f);
    command("stop");
    advance(450);
    assert(state==STOPPED && bus.stop_confirmed);
    physical_midline_mm=25.f;
    feed_rate=false;
}

static void r31_63_heavy_drift_and_laser_loss(void) {
    init_sim_x_tune(false);
    simulated_yaw=0.f; physical_midline_mm=0.f;
    sample_moving_ranges=true;
    lateral_slip_ratio=0.30f;
    turn_bias_at_500=-2.2f;
    ground_x=ground_yaw=ground_right_mm=0.f;
    memset(captured_faces,0,sizeof captured_faces);
    range_on=true; feed_rate=true; at_home=true; park_fails=false;
    cold_boot(0,true);
    advance(120);
    command("row220 right");
    advance(120);
    assert(request(V_ROW_READY,0,0,0)==RW_ACCEPTED);
    float min_gap=75.f, max_yaw=0.f;
    for (unsigned i=0;i<2500;++i) {
        advance(1);
        float theta=.01745329f*ground_yaw;
        float hull=.5f*(fabsf(cosf(theta))*bus.nav.body_length+fabsf(sinf(theta))*bus.nav.body_width);
        float offset=fabsf(ground_x-physical_midline_mm);
        min_gap=fminf(min_gap,200.f-hull-offset);
        max_yaw=fmaxf(max_yaw,fabsf(ground_yaw));
    }
    assert(state==RUN && patrol.phase==RW_SCOUT);
    assert(patrol.drift_slip>0.15f && min_gap>=bus.nav.margin && fabsf(ground_yaw)<3.5f && max_yaw<4.5f);
    /* Both lasers drop out mid-run: stay in motion with latched drift_slip and heading trim. */
    range_on=false;
    for (unsigned i=0;i<1500;++i) {
        advance(1);
        max_yaw=fmaxf(max_yaw,fabsf(ground_yaw));
    }
    assert(state==RUN && patrol.phase==RW_SCOUT && patrol.command>0.f && patrol.drift_slip>0.15f);
    assert(fabsf(ground_x)<55.f && fabsf(ground_yaw)<3.5f);
    range_on=true;
    command("stop");
    advance(450);
    assert(state==STOPPED && bus.stop_confirmed);
    sample_moving_ranges=false;
    lateral_slip_ratio=0.f;
    turn_bias_at_500=0.f;
    physical_midline_mm=25.f;
    feed_rate=false;
}

static void r31_64_spinout_and_yaw_priority(void) {
    /* 1. Single-wheel spin-out triggers fast independent wheel_over_trim and traction scale-back. */
    reset_wheel_smoother();
    wheel_cmd_active=true;
    for (unsigned i=0;i<4;++i) wheel_cmd_rpm[i]=47.f;
    memset(&bus,0,sizeof bus);
    bus.speed_mask=15u; bus.c.fresh_ms=200u;
    for (unsigned i=0;i<4;++i) {
        bus.speed_ms[i]=sim_ms;
        bus.speed_rpm[i]=(i==3u) ? 140.f : 47.f;
    }
    for (unsigned k=0;k<3;++k) {
        float rpm[4]={47.f,47.f,47.f,47.f};
        apply_lateral_wheel_guard(rpm,-1,0.01f,sim_ms);
    }
    assert(wheel_guard_scale<0.90f && wheel_over_trim[3]<-5.f);
    reset_wheel_smoother();

    /* 2. course_heading_turn bleeds opposing/swing-pushing trim fast on high yaw_rate. */
    trim=4.0f; row_turn=0.f; speed=200.f;
    float turn=0.f;
    for (unsigned k=0;k<3;++k) turn=course_heading_turn(0.5f,12.0f,0.02f,true,false);
    assert(trim<3.95f && turn<-5.0f);
    trim=0.f; row_turn=0.f;

    /* 3. tick_jog at yaw=6.3 deg, along=41 mm/s does not starve row_turn to 0.0 dps. */
    init_sim_x_tune(false);
    range_on=true; feed_rate=true; simulated_yaw=0.f; physical_midline_mm=30.f;
    ground_x=ground_yaw=ground_right_mm=0.f;
    cold_boot(0,true);
    advance(120);
    command("row220 jog left 2200 rearover 10");
    assert(state==RUN && mission==BASE_JOG);
    await_s(20.f);
    simulated_yaw=6.3f; fixture_yaw_rate=0.f;
    patrol.command=41.f; patrol.velocity=41.f; patrol.recenter_angle=-15.f;
    advance(20);
    assert(row_turn<=-10.f);
    command("stop");
    advance(450);
    assert(state==STOPPED && bus.stop_confirmed);
    simulated_yaw=0.f; physical_midline_mm=25.f; feed_rate=false;
}

static void r31_65_low_speed_ratio_and_drift_guard(void) {
    /* 1. row_patrol_observe_drift ignores samples below 80 mm/s. */
    RowPatrol rp;
    row_patrol_init(&rp,-1,0);
    NavConfig cfg=nav_default_config();
    NavRange rays[4]={0};
    rays[NAV_FRONT]=(NavRange){95.f,100u,NAV_HIT};
    rays[NAV_REAR]=(NavRange){35.f,100u,NAV_HIT};
    rp.velocity=60.f; rp.s=50.f;
    row_patrol_observe_drift(&rp,&cfg,rays,120u,1.f,0.f);
    assert(!rp.drift_origin_valid && rp.drift_samples==0u);

    /* 2. Low-speed lateral jog caps |forward| <= 0.26 * along so diagonal wheels keep turning. */
    init_sim_x_tune(false);
    range_on=true; feed_rate=true; simulated_yaw=0.f; physical_midline_mm=50.f;
    ground_x=ground_yaw=ground_right_mm=0.f;
    cold_boot(0,true);
    advance(120);
    command("row220 jog left 2200 rearover 10");
    assert(state==RUN && mission==BASE_JOG);
    await_s(25.f);
    patrol.recenter_angle=25.f;
    patrol.command=100.f; patrol.velocity=100.f;
    advance(20);
    float along_now=fabsf(row_left_command);
    if (along_now>=15.f && along_now<180.f) {
        assert(fabsf(row_forward_command)<=0.26f*along_now+0.5f);
    }
    command("stop");
    advance(450);
    assert(state==STOPPED && bus.stop_confirmed);
    physical_midline_mm=25.f; feed_rate=false;
}

static void r31_66_laser_guard_no_wheel_reversal(void) {
    init_sim_x_tune(false);
    cold_boot(0,true);
    memset(&laser_guard,0,sizeof laser_guard);
    patrol.direction=-1;
    patrol.rear_extension_mm=patrol.rear_reserve_mm=0.f;
    float half_l=0.5f*bus.nav.body_length;
    float f30=30.f+half_l-bus.nav.sensor_offset[NAV_FRONT];
    float r120=120.f+half_l-bus.nav.sensor_offset[NAV_REAR];
    NavRange rays[4]={0};
    rays[NAV_FRONT]=(NavRange){f30,100u,NAV_HIT};
    rays[NAV_REAR]=(NavRange){r120,100u,NAV_HIT};
    float push=0.f, cap=0.f;
    const char *why=NULL;
    assert(jog_laser_guard(rays,100u,1.f,0.f,true,0.02f,&push,&cap,&why));
    rays[NAV_FRONT].stamp_ms=150u; rays[NAV_REAR].stamp_ms=150u;
    assert(jog_laser_guard(rays,150u,1.f,0.f,true,0.20f,&push,&cap,&why));
    assert(push==0.f && cap>1e5f);

    float f5=5.f+half_l-bus.nav.sensor_offset[NAV_FRONT];
    float r145=145.f+half_l-bus.nav.sensor_offset[NAV_REAR];
    rays[NAV_FRONT]=(NavRange){f5,200u,NAV_HIT};
    rays[NAV_REAR]=(NavRange){r145,200u,NAV_HIT};
    assert(jog_laser_guard(rays,200u,1.f,0.f,true,0.02f,&push,&cap,&why));
    rays[NAV_FRONT].stamp_ms=250u; rays[NAV_REAR].stamp_ms=250u;
    assert(jog_laser_guard(rays,250u,1.f,0.f,true,0.20f,&push,&cap,&why));
    assert(push<-30.f && push>=-52.f && cap>=65.f);
    memset(&laser_guard,0,sizeof laser_guard);
}

int main(int argc,char **argv) {
    if (argc==2 && !strcmp(argv[1],"servo")) {
        ridge_visual_servo();
        puts("row220: same-target visual stop and reach, bidirectional refinement, and pick interlock passed");
        return 0;
    }
    if (argc==2 && !strcmp(argv[1],"ridge-tuning")) {
        ridge_tuning();
        jog_correction_and_stall();
        manual_jog_startup(false);
        manual_jog_startup(true);
        manual_jog_holds_ramp_for_late_wheel();
        x_firmware_boot_sync_and_config();
        x42_profile_readback();
        drive_ack_mode_sync();
        r31_61_laser_and_yaw_guards();
        r31_62_ridge_center_smooth_stop();
        r31_63_heavy_drift_and_laser_loss();
        r31_64_spinout_and_yaw_priority();
        r31_65_low_speed_ratio_and_drift_guard();
        r31_66_laser_guard_no_wheel_reversal();
        puts("row220: four-wheel startup following, recentering, stall retry, hold, and drive protection passed");
        return 0;
    }
    app_init();
    advance(150); at_home=false; command("row220 left"); advance(20);
    assert(request(V_ROW_READY,0,0,0)==RW_ACCEPTED); advance(200);
    assert(patrol.phase==RW_FAULT && nonzero_syncs==0);
    /* After all four stop acknowledgements, an explicit new departure can
     * reestablish fresh feedback following a transient CAN1 error. */
    bus.mode=BASE_FAULT; bus.fault=true; bus.stop_confirmed=true;
    at_home=true;
    inject_rr_start_flag=true;
    start_pass(true);
    await_s(190.f); assert(!inject_rr_start_flag);
    range_on=false; advance(4000);
    assert(patrol.phase==RW_SCOUT && patrol.s<395.f && !wheel[1] && !wheel[2] && !wheel[3] && !wheel[4]);
    range_on=true; advance(120);
    pick(1,600,false); pick(2,1050,true);
    assert(request(V_ROW_PLAN,3,500,0)==RW_NOT_READY);
    assert(request(V_ROW_PLAN,3,1420,0)==RW_ACCEPTED);
    assert(request(V_ROW_SKIP,3,0,0)==RW_SKIPPED);
    await_s(2150.f); advance(5000);
    assert(patrol.phase==RW_DONE && state==DONE && fabsf(patrol.s-ROW_LENGTH_MM)<=5.f);
    assert(fabsf(bus.od.y_mm-patrol.s)<.1f && arm_calls==2);
    start_pass(false);
    await_s(1990.f); park_fails=true;
    pick(1,2200,true); advance(250);
    assert(patrol.phase==RW_FAULT && bus.od.y_mm<-2194.f);
    assert(!wheel[1] && !wheel[2] && !wheel[3] && !wheel[4] && arm_calls==3);
    /* Independent power-up with K1 mode not selected. */
    sim_ms+=300; queued=false; at_home=true; park_fails=false;
    app_init(); all_keys();
    cancel_before_departure();
    open_pass();
    retry_stow_with_key();
    open_heading_rate();
    cold_first_key();
    measured_ridge_handoff();
    board_braking_telemetry();
    ridge_speed_and_remote_start();
    idle_wheel_feedback_report();
    idle_four_wheel_power();
    wheel_stall_config_roundtrip();
    wheel_torque_config_roundtrip();
    long_auto_pick_start();
    ridge_visual_servo();
    loaded_lateral_jog_curve();
    bounded_jogs();
    long_right_jog();
    extended_right_jog();
    ridge_centered_jogs();
    ridge_jog_acquisition();
    fast_jog_encoder_gate();
    adaptive_follow_hold();
    guided_cold_start();
    guided_short_start();
    cold_center_budget();
    trace_single_face_clearance();
    moving_skewed_pair();fast_jog_near_ridge_and_loss();
    strict_heading_at_departure_and_in_motion();
    adaptive_heading_recovery();
    adaptive_start_rate_pulse();
    loaded_normal_drift();
    directional_training();
    train_pose_recovery();
    adaptive_profile_rollback();
    adaptive_three_metre_training();
    start_tracking_recovery();
    skewed_alignment_pair();leading_wheels_only();
    x_firmware_boot_sync_and_config();
    puts("row220: ridges and open 2200mm, encoder drift and heading correction, right-camera handshake, stow, fruit/empty, all keys passed");
    return 0;
}
