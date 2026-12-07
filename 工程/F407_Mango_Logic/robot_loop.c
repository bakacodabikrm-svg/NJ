#include "robot_loop.h"
#include <math.h>
#include <string.h>

static void apply_wheel_limit(Robot *r) {
    float limit = r->base.nav.max_rpm;
    if (r->base.c.wire_per_rpm) {
        float motor_limit = (float)r->base.c.wire_limit / r->base.c.wire_per_rpm;
        if (motor_limit < limit)
            limit = motor_limit;
    }
    r->mission.cfg.nav.max_rpm = limit;
}

bool robot_init(Robot *r, const MissionConfig *mission, const BaseConfig *base, int yaw_sign,
                uint32_t imu_max_ms) {
    if (!r || !mission || !base || (yaw_sign != 1 && yaw_sign != -1) || !imu_max_ms)
        return false;
    memset(r, 0, sizeof *r);
    wit_imu_init(&r->imu);
    r->yaw_sign = yaw_sign;
    r->imu_age_ms = imu_max_ms;
    if (!mission_init(&r->mission, mission) || !base_init(&r->base, base, &mission->nav))
        return false;
    apply_wheel_limit(r);
    return true;
}
bool robot_confirm_x(Robot *r, unsigned side, bool physically_at_mark) {
    if (!r || side >= ARM_SIDES || r->started)
        return false;
    r->x_confirmed[side] = physically_at_mark;
    return physically_at_mark;
}
static bool imu_ready(const Robot *r, uint32_t now) {
    return wit_imu_yaw_fresh(&r->imu, now, r->imu_age_ms) &&
           wit_imu_gyro_fresh(&r->imu, now, r->imu_age_ms);
}
bool robot_start(Robot *r, uint32_t now) {
    if (!r || r->started || r->halted || !r->x_confirmed[0] || !r->x_confirmed[1] || !imu_ready(r, now))
        return false;
    float rate = r->yaw_sign * r->imu.sample.gyro_z_dps;
    if (fabs(rate) > 2 || !base_start(&r->base, 0))
        return false;
    /* The drive's speed scale may have been confirmed after initialisation. */
    apply_wheel_limit(r);
    r->started = mission_start(&r->mission, r->yaw_sign * r->imu.sample.yaw_deg, now);
    if (!r->started)
        base_stop(&r->base);
    return r->started;
}
void robot_stop(Robot *r, uint32_t now) {
    if (!r || r->halted)
        return;
    r->halted = true;
    r->halt_retry_ms = now;
    if (r->started) {
        arms_abort(&r->mission.arms, now);
        if (r->base.mode != BASE_FAULT)
            base_stop(&r->base);
        memset(&r->mission.drive, 0, sizeof r->mission.drive);
    }
}
void robot_imu_byte(Robot *r, uint8_t byte, uint32_t rx_ms) { wit_imu_feed(&r->imu, byte, rx_ms); }
bool robot_pc_pick_line(Robot *r,const char *line,uint32_t now,void *uart,PcPickWrite write){
    if(!r||!line||!write)return false;
    PcPickPort port;
    port.uart=uart;port.write=write;
    port.controller=&r->mission;port.submit=mission_submit_pc_pick;
    bool ready=r->started&&!r->halted&&!r->base.fault&&
               now-r->sensed.now_ms<=r->mission.cfg.arms.feedback_ttl_ms;
    return pc_pick_line(&r->pc_picks,&port,line,now,ready);
}
bool robot_x5_byte(Robot *r, uint8_t byte, uint32_t rx_ms) {
    VisionPacket packet;
    return wire_feed(&r->wire, byte, &packet) && r->started && !r->halted &&
           mission_reply(&r->mission, &packet, rx_ms);
}
bool robot_can1_rx(Robot *r, const mc_frame_t *frame, bool ext, bool remote, uint32_t rx_ms) {
    bool accepted = base_rx(&r->base, frame, ext, remote, rx_ms);
    if (r->base.fault)
        robot_stop(r, rx_ms);
    return accepted;
}
static void upper_dispatch(Robot *r, const RobotIo *io);
void robot_can1_poll(Robot *r, uint32_t now, const RobotIo *io) {
    if (r && io && r->started) {
        base_poll(&r->base, now, io->can1, io->context);
        if (r->base.fault)
            robot_stop(r, now);
        /* Continue retrying upper HOLDs immediately while CAN1 recovers.
           During contact a HOLD retains claw/load and brakes the Z axis. */
        if (r->halted && io->upper_command)
            upper_dispatch(r, io);
    }
}
static void upper_dispatch(Robot *r, const RobotIo *io) {
    for (unsigned s = 0; s < ARM_SIDES; s++)
        for (unsigned a = 0; a < ARM_AXES; a++) {
            const arm_command_t *cmd = &r->mission.arms.side[s].cmd[a];
            if (cmd->serial != r->upper_sent[s][a] && io->upper_command(io->context, s, a, cmd))
                r->upper_sent[s][a] = cmd->serial;
        }
}
void robot_tick(Robot *r, uint32_t now, const NavRange range[4], const arm_fb_t upper[2],
                const RobotIo *io) {
    if (!r || !r->started || !io)
        return;
    if (!range || !upper || !io->upper_command || !io->x5_uart || !io->can1)
        robot_stop(r, now);
    robot_can1_poll(r, now, io);
    if (r->base.fault)
        robot_stop(r, now);
    if (!r->halted) {
        NavInput *in = &r->sensed;
        in->now_ms = now;
        in->yaw_deg = r->yaw_sign * r->imu.sample.yaw_deg;
        in->yaw_rate_dps = r->yaw_sign * r->imu.sample.gyro_z_dps;
        in->yaw_ok = imu_ready(r, now);
        memcpy(in->range, range, sizeof in->range);
        base_nav_feedback(&r->base, in, in->yaw_deg - r->mission.nav.target_yaw);
        bool still = nav_is_stopped(in);
        for (unsigned s = 0; s < ARM_SIDES; s++)
            if (r->x_confirmed[s] && r->mission.arms.side[s].state == ARM_UNREFERENCED &&
                arms_mark_x(&r->mission.arms, s, true, still, &upper[s], now))
                r->x_confirmed[s] = false;
        mission_tick(&r->mission, in, upper);
        if (r->mission.expired || r->base.fault)
            robot_stop(r, now);
        else {
            base_command(&r->base, r->mission.drive.rpm, now);
            for (unsigned s = 0; s < ARM_SIDES; s++) {
                VisionPacket p;
                uint8_t bytes[WIRE_SIZE];
                if (mission_request(&r->mission, s, &upper[s], now, &p)) {
                    wire_encode(bytes, &p);
                    /* Lost UART requests expire in mission; no false observation is created. */
                    io->x5_uart(io->context, bytes, sizeof bytes);
                }
            }
        }
    }
    if (r->halted && !upper)
        r->upper_stop_confirmed = false;
    if (r->halted && upper) {
        bool retry = now - r->halt_retry_ms >= 80;
        r->upper_stop_confirmed = true;
        for (unsigned s = 0; s < ARM_SIDES; s++)
            for (unsigned a = 0; a < ARM_AXES; a++) {
                const arm_command_t *cmd = &r->mission.arms.side[s].cmd[a];
                const arm_axis_fb_t *fb = &upper[s].axis[a];
                if (cmd->op != ARM_HOLD || !fb->online || !fb->stopped ||
                    fb->accepted_serial != cmd->serial ||
                    now - fb->received_ms > r->mission.arms.config.feedback_ttl_ms) {
                    r->upper_stop_confirmed = false;
                    if (retry)
                        r->upper_sent[s][a] = 0; /* idempotent retry with the same serial */
                }
            }
        if (retry)
            r->halt_retry_ms = now;
    }
    if (io->upper_command)
        upper_dispatch(r, io);
}
