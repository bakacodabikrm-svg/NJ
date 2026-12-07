#include "app.h"
#include "base_bus.h"
#include "platform.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t now;
static bool queued, gyro_on, drop_id4, k1_down, led;
static unsigned sent[256];
static bool reject_sync, sim_x_fw;
static mc_frame_t reply;
static int staged[5], raw[5], last_nonzero[5], scale, mask;
static int starts, moves, stops, all_stopped, last_accel, no_yaw, holds, reported_peak;
static uint16_t last_x_accel;
static double turns[5];
static float yaw, yaw_rate;
void platform_ready_led(bool on) { led = on; }

void platform_uart_write(const char *s) {
    if (!strcmp(s, "DRIVE\r\n")) ++starts;
    if (!strncmp(s, "HOLD:", 5)) ++holds;
    const char *peak = strstr(s, " peak_cdeg=");
    if (peak) reported_peak = atoi(peak + strlen(" peak_cdeg="));
    if (strstr(s, "Stopped: four zero")) ++all_stopped;
    if (strstr(s, "NO YAW")) ++no_yaw;
}
bool platform_can_send(void *ctx, const mc_frame_t *f) {
    unsigned id = f->id >> 8, op = f->data[0];
    int value;
    (void)ctx;
    assert(!queued && f->data[f->dlc-1] == 0x6b);
    ++sent[op];
    if (op == 0xff) {
        assert(id == 0 && mask == 30 && f->dlc == 3 && f->data[1] == 0x66);
        if (reject_sync) return false;
        memcpy(raw, staged, sizeof raw);
        mask = 0;
        if (raw[1] != 0) { memcpy(last_nonzero, raw, sizeof raw); ++moves; }
        return true;
    }
    assert(id >= 1 && id <= 4 && !(f->id & 255));
    if (drop_id4 && id == 4) return true;
    queued = true;
    memset(&reply, 0, sizeof reply);
    reply.id = f->id;
    reply.data[0] = (uint8_t)op;
    reply.dlc = 3;
    reply.data[1] = 2;
    switch (op) {
    case 0xf3: break;
    case 0x36: {
        double ppr = sim_x_fw ? 3600.0 : 65536.0;
        uint32_t p = (uint32_t)fabs(turns[id] * ppr);
        reply.dlc = 7;
        reply.data[1] = turns[id] < 0;
        for (int j = 0; j < 4; ++j) reply.data[5-j] = (uint8_t)(p >> (8*j));
        break;
    }
    case 0x35:
        value = sim_x_fw ? abs(raw[id]) : abs(raw[id]) / scale;
        reply.dlc = 5;
        reply.data[1] = raw[id] < 0;
        reply.data[2] = (uint8_t)(value >> 8);
        reply.data[3] = (uint8_t)value;
        break;
    case 0x3a: reply.data[1] = 1; break;
    case 0x24: reply.dlc=4; reply.data[1]=0x3a; reply.data[2]=0x98; break;
    case 0xf6:
        if (sim_x_fw) {
            assert(f->dlc == 8 && f->data[6] == 1);
            last_x_accel = (uint16_t)((f->data[2] << 8) | f->data[3]);
            staged[id] = ((f->data[4] << 8) | f->data[5]) * (f->data[1] ? -1 : 1);
        } else {
            assert(f->dlc == 7 && f->data[5] == 1);
            staged[id] = ((f->data[2] << 8) | f->data[3]) * (f->data[1] ? -1 : 1);
            last_accel = f->data[4];
        }
        mask |= 1 << id;
        break;
    case 0xfe: raw[id] = staged[id] = 0; ++stops; break;
    default: assert(0);
    }
    reply.data[reply.dlc-1] = 0x6b;
    return true;
}
static void gyro_frame(uint8_t type, float value, float fs) {
    uint8_t bytes[11] = {0x55};
    uint16_t bits = (uint16_t)(int16_t)(value * (32768.f/fs));
    bytes[1] = type;
    bytes[6] = (uint8_t)bits;
    bytes[7] = (uint8_t)(bits >> 8);
    for (int i = 0; i < 10; ++i) bytes[10] += bytes[i];
    for (int i = 0; i < 11; ++i) app_imu_byte(bytes[i], now);
}
static void advance(unsigned ms, bool pressed) {
    for (unsigned i = 0; i < ms; ++i, ++now) {
        for (int m = 1; m <= 4; ++m) turns[m] += raw[m] / (60000.0 * scale);
        if (gyro_on && !(now % 20)) {
            gyro_frame(0x52, yaw_rate, 2000);
            gyro_frame(0x53, yaw, 180);
        }
        if (queued) { queued = false; app_can_rx(&reply, now); }
        app_tick(now, pressed, k1_down);
    }
}
static void command(const char *s) {
    while (*s) app_console_byte((uint8_t)*s++, now);
    app_console_byte('\r', now);
}
static void reset(int input_scale) {
    scale = input_scale;
    now = 0; gyro_on = true; drop_id4 = queued = k1_down = led = false;
    sim_x_fw = false; last_x_accel = 0;
    memset(sent, 0, sizeof sent);
    reject_sync = false;
    starts = moves = stops = all_stopped = mask = no_yaw = holds = reported_peak = 0;
    yaw = yaw_rate = 0;
    memset(turns, 0, sizeof turns); memset(raw, 0, sizeof raw); memset(staged, 0, sizeof staged);
    app_init();
}
static void poll_bus(BaseBus *b, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i, ++now) {
        if (queued) {
            queued = false;
            assert(base_rx(b, &reply, true, false, now));
        }
        base_poll(b, now, platform_can_send, NULL);
    }
}
static void test_x5_station_wheels(void) {
    BaseBus b;
    BaseConfig c=base_default_config();
    NavConfig nav=nav_default_config();
    reset(1);
    assert(base_init(&b,&c,&nav));
    for (;now<120;++now) {
        if (queued) { queued=false; assert(base_rx(&b,&reply,true,false,now)); }
        base_idle_speed_poll(&b,now,platform_can_send,NULL);
    }
    assert(b.speed_mask==15 && sent[0x35]>=8 && !sent[0xf3] && !sent[0xfe] && !sent[0xf6]);
    b.monitor_stopped=true;
    base_stop(&b);
    poll_bus(&b,160);
    assert(b.mode==BASE_STOPPING && b.stop_confirmed && sent[0xfe]==4);
    raw[2]=100;
    poll_bus(&b,30);
    assert(!b.stop_confirmed);
    raw[2]=0;
    poll_bus(&b,90);
    assert(b.stop_confirmed && !base_start(&b,0));
    b.monitor_stopped=false;
    poll_bus(&b,12);
    assert(b.mode==BASE_OFF && b.stop_confirmed && !sent[0xf6]);
}
static void test_velocity_batches(void) {
    BaseBus bus;
    BaseConfig config = base_default_config();
    NavConfig nav = nav_default_config();
    float goal[4] = {100,100,100,100}, zero[4] = {0};
    assert(!config.skip_unchanged_velocity);
    config.skip_unchanged_velocity = true;
    reset(1);
    assert(base_init(&bus, &config, &nav) && base_start(&bus, 0));
    poll_bus(&bus, 18);
    assert(bus.batch_submitted && sent[0xf6] == 4 && sent[0xff] == 1);
    poll_bus(&bus, 160);
    assert(sent[0xff] == 1 && sent[0xf6] == 4);
    assert(sent[0x36] == 20 && sent[0x35] == 20 && sent[0x3a] == 5);

    /* Even a brief commanded stop between polls must be staged and synchronized. */
    assert(base_command_raw(&bus, goal, now) && base_command_raw(&bus, zero, now));
    assert(base_command_raw(&bus, goal, now));
    poll_bus(&bus, 10);
    assert(sent[0xff] == 2 && sent[0xf6] == 8 && raw[1] == 0);
    poll_bus(&bus, 60);
    assert(sent[0xff] == 3 && sent[0xf6] == 12 && raw[1] == 100);
    goal[1] = 101;
    assert(base_command_raw(&bus, goal, now));
    poll_bus(&bus, 70);
    assert(sent[0xff] == 4 && sent[0xf6] == 16 && raw[3] == -101);
    ++bus.c.emm_accel;
    poll_bus(&bus, 50);
    assert(sent[0xff] == 5 && sent[0xf6] == 20 && last_accel == bus.c.emm_accel);

    /* A stale controller still issues four stops and confirms zero feedback. */
    poll_bus(&bus, 200);
    assert(bus.mode == BASE_FAULT && bus.stop_confirmed && !bus.batch_submitted && sent[0xfe] == 4);
    assert(bus.first_fault.cause==BASE_ERR_COMMAND_AGE && bus.first_fault.mode==BASE_CYCLE);
    assert(bus.first_fault.since_ms>bus.first_fault.limit_ms && bus.first_fault.limit_ms==config.command_ms);
    assert(base_init(&bus, &config, &nav) && base_start(&bus, 0));
    assert(bus.first_fault.cause==BASE_ERR_NONE);
    reject_sync = true;
    poll_bus(&bus, 160);
    assert(bus.mode == BASE_FAULT && !bus.batch_submitted && sent[0xff] == 6 && sent[0xf6] == 24);
    assert(bus.first_fault.cause==BASE_ERR_TX && bus.first_fault.step==12 &&
           bus.first_fault.id==0 && bus.first_fault.opcode==0xff && bus.first_fault.frame.data[1]==0x66);

    /* Stop after just one moving F6 is on the wire. No partial batch may run. */
    reset(1);
    assert(base_init(&bus, &config, &nav) && base_start(&bus, 0));
    poll_bus(&bus, 18);
    assert(base_command_raw(&bus, goal, now));
    while (sent[0xf6] == 4 && now < 90) poll_bus(&bus, 1);
    assert(sent[0xf6] == 5 && !bus.batch_submitted && sent[0xff] == 1);
    assert(base_command_raw(&bus, zero, now) && base_command_raw(&bus, goal, now));
    poll_bus(&bus, 8);
    assert(sent[0xf6] == 9 && sent[0xff] == 2);
    for (int id = 1; id <= 4; ++id) assert(raw[id] == 0);
    poll_bus(&bus, 70);
    assert(raw[1] == 100 && raw[3] == -101 && sent[0xff] == 3);
}
static bool refuse_frame(void *ctx,const mc_frame_t *f) {
    (void)ctx; (void)f; return false;
}
static void test_first_fault(void) {
    BaseBus b;
    BaseConfig c=base_default_config();
    NavConfig n=nav_default_config();
    c.skip_unchanged_velocity=true;
    /* Later cycles skip unchanged F6/FF. The rotating 3A motor ID is not
       necessarily the motor at step % 4. */
    reset(1);
    assert(base_init(&b,&c,&n) && base_start(&b,0));
    while (!(queued && reply.data[0]==0x3a && reply.id==(2u<<8)) && now<200)
        poll_bus(&b,1);
    assert(queued && sent[0xff]==1 && b.step==13);
    reply.data[1]=0x0d; queued=false;
    assert(base_rx(&b,&reply,true,false,now));
    const BaseFaultInfo *d=&b.first_fault;
    assert(b.mode==BASE_STOPPING && d->cause==BASE_ERR_DRIVE_FLAGS && d->mode==BASE_CYCLE);
    assert(d->step==13 && d->id==2 && d->opcode==0x3a && d->frame.dlc==3 &&
           d->frame.data[1]==0x0d && d->at_ms==now);
    base_poll(&b,now,refuse_frame,NULL);
    poll_bus(&b,160);
    assert(b.stop_confirmed && d->cause==BASE_ERR_DRIVE_FLAGS && d->at_ms+160==now);
    /* Rejected, generic or malformed replies preserve the original request
       and the actual bytes. An unrelated ID is ignored. */
    for (unsigned k=0;k<4;++k) {
        reset(1);
        assert(base_init(&b,&c,&n) && base_start(&b,0));
        base_poll(&b,0xfffffff0u,platform_can_send,NULL);
        assert(queued); queued=false;
        if (k==1) reply.data[0]=0;
        reply.data[1]=k<2 ? 0xe2 : 0x9f;
        if (k==2) reply.data[2]=0x66; /* malformed checksum */
        if (k==3) reply.id=2u<<8;
        bool consumed=base_rx(&b,&reply,true,false,0xfffffff4u);
        assert(consumed==(k<2));
        if (!consumed) base_poll(&b,0x40u,refuse_frame,NULL); /* 80 ms across wrap */
        assert(d->cause==(k==0?BASE_ERR_REJECTED_ACK:k==1?BASE_ERR_GENERIC_ACK:BASE_ERR_REPLY_TIMEOUT));
        assert(d->opcode==0xf3 && d->id==1 && d->mode==BASE_ENABLE && d->step==0);
        assert(d->since_ms==(k<2?4u:80u) && d->limit_ms==80u);
        assert(d->frame.dlc==(k==3?0u:3u));
        if (d->frame.dlc) assert(!memcmp(d->frame.data,reply.data,3));
    }
    /* A user-requested stop may itself fail to submit. */
    assert(base_init(&b,&c,&n));
    base_stop(&b); base_poll(&b,500,refuse_frame,NULL);
    assert(d->cause==BASE_ERR_TX && d->mode==BASE_STOPPING && d->step==0 &&
           d->id==1 && d->opcode==0xfe && d->frame.data[1]==0x98);
    /* A rejected encoder jump has no offending CAN ACK. */
    assert(base_init(&b,&c,&n));
    b.mode=BASE_CYCLE; b.pos_mask=15; b.zero_set=true;
    b.od_ms=100; b.sample_ms=140; b.snapshot[NAV_RL]= -65536;
    NavInput in={0}; in.now_ms=145; in.yaw_ok=true;
    base_nav_feedback(&b,&in,0);
    assert(d->cause==BASE_ERR_ODOM_JUMP && d->id==2 && d->opcode==0x36 &&
           d->since_ms==40 && d->at_ms==145 && d->delta_mm < -230.f &&
           d->limit_mm>0.f && d->limit_mm< -d->delta_mm && !d->frame.dlc);
}
static void test_drive_stall_flags(void) {
    BaseBus b;
    BaseConfig c=base_default_config();
    NavConfig n=nav_default_config();
    c.wire_per_rpm=1;
    c.skip_unchanged_velocity=true;
    reset(1);
    assert(base_init(&b,&c,&n) && base_start(&b,0));
    const float goal[4]={6,6,6,6};
    unsigned raw_samples=0;
    for (;now<1800;) {
        if (b.mode==BASE_CYCLE) assert(base_command_raw(&b,goal,now));
        if (queued && reply.id==(4u<<8) && reply.data[0]==0x3a) {
            reply.data[1]=0x05; ++raw_samples;
        }
        poll_bus(&b,1);
    }
    /* Nonzero synchronized speed, stationary simulated encoder, repeated
       raw load. Only the drive decides whether it has tripped protection. */
    assert(raw_samples>=8 && raw[4]==-6 && turns[4]==0 && b.mode==BASE_CYCLE);
    assert(b.first_fault.cause==BASE_ERR_NONE && !b.fault && !sent[0xfe]);
    const uint8_t immediate[]={0x09,0x0d,0x00,0x04};
    for (unsigned i=0;i<sizeof immediate;++i) {
        reset(1);
        assert(base_init(&b,&c,&n) && base_start(&b,0));
        while (!(queued && reply.id==(4u<<8) && reply.data[0]==0x3a) && now<250)
            poll_bus(&b,1);
        assert(queued && !b.fault);
        queued=false; reply.data[1]=immediate[i];
        assert(base_rx(&b,&reply,true,false,now));
        assert(b.mode==BASE_STOPPING && b.first_fault.cause==BASE_ERR_DRIVE_FLAGS);
        assert(b.first_fault.at_ms==now && b.first_fault.frame.data[1]==immediate[i] &&
               b.first_fault.id==4 && b.first_fault.opcode==0x3a);
        poll_bus(&b,160);
        assert(sent[0xfe]==4 && b.stop_confirmed && b.mode==BASE_FAULT);
    }
}
static void test_fault_drive_snapshot(void) {
    BaseBus b;
    BaseConfig cfg=base_default_config();
    NavConfig nav=nav_default_config();
    cfg.wire_per_rpm=1;
    reset(1);
    assert(base_init(&b,&cfg,&nav) && base_start(&b,0));
    while (!(queued && reply.id==(1u<<8) && reply.data[0]==0xf6) && now<250)
        poll_bus(&b,1);
    assert(queued && reply.data[0]==0xf6);
    reply.data[1]=0xe2;
    poll_bus(&b,1);
    uint32_t fault_ms=b.first_fault.at_ms;
    assert(b.first_fault.id==1 && b.first_fault.cause==BASE_ERR_REJECTED_ACK);
    unsigned sync_at_fault=sent[0xff], speed_at_fault=sent[0xf6];
    for (unsigned k=0;k<400;k++) {
        if (queued && (reply.id==(1u<<8) || reply.id==(4u<<8))) {
            if (reply.data[0]==0xfe) reply.data[1]=0xe2;
            if (reply.data[0]==0x3a) reply.data[1]=reply.id==(1u<<8) || k>=180 ? 0x0d : 1;
            if (reply.id==(4u<<8) && reply.data[0]==0x35) {
                if (k>=180 && k<230) queued=false; /* No feedback. */
                else if (k>=230 && k<260) reply.data[3]=3; /* Still coasting. */
            }
        }
        poll_bus(&b,1);
        if (k<295) assert(!b.stop_confirmed && b.mode==BASE_STOPPING);
    }
    const BaseFaultDrive *d=&b.fault_drive;
    assert(d->valid==7 && d->flags==0x0d && d->rpm==0 && d->mv==15000);
    assert(d->flags_ms>fault_ms && d->speed_ms>fault_ms && d->voltage_ms>fault_ms);
    assert(b.mode==BASE_FAULT && b.stop_confirmed && !b.stop[0].accepted && b.stop[0].confirmed);
    assert(!b.stop[3].accepted && !base_fault_ready(&b,now));
    for (unsigned w=1;w<4;++w) assert(b.stop[w].confirmed);
    assert(b.first_fault.at_ms==fault_ms && b.first_fault.frame.data[1]==0xe2);
    assert(sent[0xf6]==speed_at_fault && sent[0xff]==sync_at_fault);
    for (unsigned k=0;k<450;k++,now++) {
        if (queued) {
            if (reply.data[0]==0x3a && reply.id==(4u<<8) && k<230) reply.data[1]=0x0d;
            queued=false;
            assert(base_rx(&b,&reply,true,false,now));
        }
        base_poll(&b,now,platform_can_send,NULL);
        base_idle_speed_poll(&b,now,platform_can_send,NULL);
        if (k<230) assert(!base_fault_ready(&b,now));
    }
    assert(base_fault_ready(&b,now) && !base_fault_ready(&b,now+cfg.fresh_ms+1));
    assert(b.mode==BASE_FAULT && sent[0xf6]==speed_at_fault && sent[0xff]==sync_at_fault);
    assert(base_init(&b,&cfg,&nav) && !b.fault_drive.valid);
}
static void test_x_firmware_bus(void) {
    BaseBus bus;
    BaseConfig cfg = base_default_config();
    NavConfig nav = nav_default_config();
    cfg.x_firmware = true;
    cfg.wire_per_rpm = 1;
    assert(!base_init(&bus, &cfg, &nav));
    cfg.wire_per_rpm = 10;
    cfg.wire_limit = 7000;
    cfg.x_accel = 160;
    cfg.skip_unchanged_velocity = true;
    reset(10);
    sim_x_fw = true;
    assert(base_init(&bus, &cfg, &nav) && base_start(&bus, 0.f));
    assert(base_pos_per_rev(&bus) == 3600.f);
    float goal[4] = {-60.f, 60.f, 60.f, -60.f}; /* Pure left (+y) at 60 RPM wheel speed = 600 raw */
    for (unsigned k = 0; k < 20u; ++k) {
        for (int m = 1; m <= 4; ++m) turns[m] += raw[m] / 600000.0;
        poll_bus(&bus, 1);
        if (bus.mode == BASE_CYCLE) assert(base_command_raw(&bus, goal, now));
    }
    assert(bus.batch_submitted && last_x_accel == 160);
    assert(raw[1] == -600 && raw[2] == 600 && raw[3] == -600 && raw[4] == 600);
    for (unsigned k = 0; k < 120u; ++k) {
        for (int m = 1; m <= 4; ++m) turns[m] += raw[m] / 600000.0;
        poll_bus(&bus, 1);
        assert(base_command_raw(&bus, goal, now));
        NavInput step_in = {0}; step_in.now_ms = now; step_in.yaw_ok = true;
        base_nav_feedback(&bus, &step_in, 0.f);
    }
    assert(sent[0xff] == 1u && fabs(bus.speed_rpm[NAV_FL] + 60.f) < 0.2f && fabs(bus.speed_rpm[NAV_FR] - 60.f) < 0.2f);
    NavInput in = {0}; in.now_ms = now; in.yaw_ok = true;
    base_nav_feedback(&bus, &in, 0.f);
    assert(in.odom_ok && in.y_mm > -495.f && fabs(in.x_mm - 200.f) < 1.f);
    bus.c.x_accel = 260;
    poll_bus(&bus, 45);
    assert(sent[0xff] == 2u && last_x_accel == 260);
    sim_x_fw = false;
}
int main(void) {
    test_fault_drive_snapshot();
    test_x5_station_wheels();
    test_velocity_batches();
    test_x_firmware_bus();
    test_first_fault();
    test_drive_stall_flags();
    for (int pass = 0; pass < 2; ++pass) {
        reset(pass ? 10 : 1);
        yaw = 179;
        advance(400, true); /* held during power-up */
        assert(!starts && !moves && !queued);
        advance(40, false); advance(8, true); advance(40, false);
        assert(!starts && !moves);
        advance(200, true);
        assert(starts == 1 && moves && last_accel == 100);
        assert(raw[1]==200 && raw[2]==200 && raw[3]==-200 && raw[4]==-200);
        yaw = -179; advance(180, true);
        assert(raw[1] > 200 && raw[1] < 240 && -raw[3] < 200 && -raw[3] > 160);
        advance(6200, true); /* Fixed 2-degree offset even beyond the old brake timeout. */
        assert(raw[1] > 0 && raw[1] == raw[2] && raw[1] == raw[3] && raw[1] == raw[4]);
        assert(!holds && !stops);
        yaw = 179; advance(200, true);
        assert(holds == 1 && !stops);
        for (int i = 1; i <= 4; ++i) assert(!raw[i]);
        yaw = 179.45f; advance(100, true); /* Subthreshold noise after settling. */
        assert(!raw[1] && !raw[3]);
        yaw = 175.6f; advance(120, true); /* Disturb it by 3.4 degrees in HOLD. */
        assert(raw[1] < 0 && raw[1] >= -18 && raw[1] == raw[2] && raw[1] == raw[3] && raw[1] == raw[4]);
        command("status"); assert(reported_peak >= 339 && reported_peak <= 341);
        yaw = 178.55f; advance(100, true); /* Still correcting on the way back. */
        assert(raw[1] < 0 && raw[1] == raw[3]);
        yaw = 178.8f; advance(120, true);
        for (int i = 1; i <= 4; ++i) assert(!raw[i]);
        command("stop"); advance(200, true);
        assert(all_stopped == 1 && starts == 1 && stops == 4);
        for (int i = 1; i <= 4; ++i) assert(!raw[i]);
        command("speed 100"); command("acc 85");
        advance(50, false); advance(180, true);
        assert(starts == 2 && raw[1] == 100 && last_accel == 85);
        advance(50, false); advance(200, true);
        assert(all_stopped == 2 && stops == 8);
    }
    reset(1); gyro_on = false;
    advance(50, false); advance(100, true); assert(!starts && no_yaw == 1);
    gyro_on = true; advance(200, true); assert(!starts);
    advance(50, false); advance(200, true); assert(starts == 1);
    gyro_on = false; advance(600, false); assert(all_stopped == 1);
    reset(1); drop_id4 = true;
    advance(50, false); advance(300, true); assert(!starts && !moves && stops >= 3);
    reset(1); gyro_on = false; advance(60, false); assert(!led);
    gyro_on = true; advance(50, false); assert(led);
    advance(200, true); assert(starts == 1 && !led);
    k1_down = true; advance(200, true); assert(all_stopped == 1 && !led);
    k1_down = false; advance(200, true); assert(led && starts == 1);
    advance(50, false); advance(200, true); assert(starts == 2);
    reset(1); advance(50, false); advance(3500, true); assert(holds == 1);
    yaw = 3.4f; advance(100, false); assert(raw[1] && raw[1] == raw[3]);
    k1_down = true; advance(200, false); assert(all_stopped == 1 && stops == 4);
    k1_down = false; advance(500, false); assert(!raw[1] && starts == 1);
    advance(3500, true); assert(holds == 2);
    gyro_on = false; advance(600, true); assert(all_stopped == 2 && !raw[3]);
    /* Feed measured yaw back from a simple differential yaw plant. The right
       wheels use the opposite motor sign. Inject a brake disturbance once. */
    for (int pass = 0; pass < 2; ++pass) {
        reset(pass ? 10 : 1); advance(50, false); advance(3010, true);
        yaw = 3.41f;
        for (int ms = 0; ms < 10000; ++ms) {
            float target_rate = .5f * (-raw[3] - raw[1]) / scale;
            yaw_rate += (target_rate - yaw_rate) / 80.f;
            yaw += yaw_rate * .001f;
            advance(1, true);
        }
        assert(holds == 1 && !stops && fabsf(yaw) < .35f && !raw[1] && !raw[3]);
    }
    puts("PASS: K0/K1, gyro, CAN sync, 200/100, both scales, moving yaw, timed brake under sustained offset, active hold, hysteresis, full-run peak, stop override, feedback loss.");
    return 0;
}
