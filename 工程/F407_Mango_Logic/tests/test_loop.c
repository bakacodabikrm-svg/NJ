#include "../robot_loop.h"
#include <stdio.h>
#include <string.h>

#define CHECK(x)                                                                                       \
    do {                                                                                               \
        if (!(x)) {                                                                                    \
            printf("robot fault test failed at %d\n", __LINE__);                                       \
            return 1;                                                                                  \
        }                                                                                              \
    } while (0)
typedef struct {
    unsigned sent[2][3], wrong, can_count;
    bool online;
    mc_frame_t last;
} Capture;
static bool offline(void *p, const mc_frame_t *f) {
    Capture *c = p;
    c->can_count++;
    c->last = *f;
    return c->online;
}
static bool capture(void *p, unsigned s, unsigned a, const arm_command_t *cmd) {
    Capture *c = p;
    if (cmd->op != ARM_HOLD)
        ++c->wrong;
    ++c->sent[s][a];
    return !(s == 0 && a == ARM_Z && c->sent[s][a] == 1);
}
static bool uart(void *p, const uint8_t *f, unsigned len) {
    (void)p;
    (void)f;
    (void)len;
    return true;
}
int main(void) {
    Robot r = {0};
    Capture cap = {0};
    RobotIo io = {0};
    NavRange ranges[4] = {0};
    arm_fb_t fb[2] = {0};
    MissionConfig m = {0};
    m.nav = nav_default_config();
    arm_geometry_t g = {200, 300, 35, 0, 20, 10, 18, 12, .7f};
    m.arms.side[0] = m.arms.side[1] = g;
    m.approach_mm = 290;
    m.jaw_x_tol_mm = 14;
    m.reidentify_mm = 32;
    m.poll_ms = 35;
    m.reply_ms = 160;
    m.arms.motion_timeout_ms = 8000;
    m.arms.observation_timeout_ms = 2300;
    m.arms.feedback_ttl_ms = 100;
    m.arms.vision_ttl_ms = 190;
    m.arms.still_dwell_ms = 80;
    m.ridge_top_mm = 120;
    m.tool_below_mm = 45;
    m.tool_side_mm = 35;
    m.tool_foreaft_mm = 40;
    BaseConfig base = base_default_config();
    io.context = &cap;
    io.can1 = offline;
    io.upper_command = capture;
    io.x5_uart = uart;
    base.wire_per_rpm = 10;
    CHECK(robot_init(&r, &m, &base, 1, 120));
    CHECK(r.mission.cfg.nav.max_rpm == 20);
    CHECK(robot_confirm_x(&r, 0, true) && robot_confirm_x(&r, 1, true));
    CHECK(!robot_start(&r, 5)); /* no valid IMU */
    for (int k = 0; k < 2; k++) {
        uint8_t f[11] = {0x55, 0x52};
        f[1] += (uint8_t)k;
        f[7] = k ? 0x40 : 0;
        for (unsigned j = 0; j < 10; j++)
            f[10] += f[j];
        for (unsigned j = 0; j < 11; j++)
            robot_imu_byte(&r, f[j], 10);
    }
    CHECK(r.imu.sample.yaw_deg == 90 && r.imu.sample.gyro_z_dps == 0);
    r.base.c.wire_per_rpm = 0;
    CHECK(!robot_start(&r, 11));
    r.base.c.wire_per_rpm = 2;
    CHECK(!robot_start(&r, 11) && r.base.mode == BASE_OFF);
    r.base.c.wire_per_rpm = 1;
    robot_tick(&r, 11, ranges, fb, &io);
    robot_can1_poll(&r, 11, &io);
    CHECK(cap.can_count == 0 && cap.sent[0][0] == 0 && robot_start(&r, 12));
    CHECK(r.mission.cfg.nav.max_rpm == m.nav.max_rpm);
    cap.online = true;
    const unsigned enable_ids[4] = {1, 3, 2, 4}; /* FL, FR, RL, RR */
    for (unsigned i = 0; i < 4; i++) {
        mc_frame_t reply = {0};
        robot_can1_poll(&r, 14 + i, &io);
        CHECK(cap.last.data[0] == 0xf3 && cap.last.id == enable_ids[i] * 256);
        reply.id = cap.last.id;
        reply.dlc = 3;
        reply.data[0] = 0xf3;
        reply.data[1] = 2;
        reply.data[2] = 0x6b;
        CHECK(robot_can1_rx(&r, &reply, true, false, 14 + i));
    }
    CHECK(r.base.mode == BASE_CYCLE && r.mission.nav.target_yaw == 90);
    cap.online = false;
    r.mission.arms.side[0].state = ARM_PULL;
    r.mission.arms.side[1].state = ARM_GRIP;
    robot_can1_poll(&r, 100, &io);
    CHECK(r.halted && r.base.mode == BASE_STOPPING && !r.base.stop_confirmed &&
          !r.upper_stop_confirmed);
    VisionPacket packet = {0};
    uint8_t old[WIRE_SIZE];
    packet.op = V_DETACH;
    packet.status = V_DETACHED;
    packet.job = 42;
    packet.seq = 7;
    wire_encode(old, &packet);
    for (unsigned i = 0; i < WIRE_SIZE; i++)
        CHECK(!robot_x5_byte(&r, old[i], 100));
    CHECK(r.mission.arms.side[0].state == ARM_FAULT && r.mission.arms.side[1].state == ARM_FAULT);
    robot_can1_poll(&r, 101, &io);
    CHECK(cap.sent[0][ARM_Z] == 2 && cap.wrong == 0);
    robot_tick(&r, 182, ranges, fb, &io);
    CHECK(!r.upper_stop_confirmed && cap.sent[0][ARM_Z] == 3);
    for (unsigned s = 0; s < 2; s++)
        for (unsigned a = 0; a < 3; a++) {
            fb[s].axis[a].online = true;
            fb[s].axis[a].stopped = true;
            fb[s].axis[a].received_ms = 183;
            fb[s].axis[a].accepted_serial = r.mission.arms.side[s].cmd[a].serial;
            CHECK(cap.sent[s][a] >= 1);
        }
    robot_tick(&r, 184, ranges, fb, &io);
    CHECK(r.upper_stop_confirmed && !r.base.stop_confirmed && cap.wrong == 0);
    robot_tick(&r, 300, ranges, fb, &io);
    CHECK(!r.upper_stop_confirmed);
    puts("CAN1 failure during grip/pull holds all CAN2 axes and verifies independent feedback");
    return 0;
}
