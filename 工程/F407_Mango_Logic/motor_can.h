#ifndef MOTOR_CAN_H
#define MOTOR_CAN_H
#include <stdint.h>
#include <stdbool.h>

/* ZDT_X42S manual V1.0.5 (260527). Explicit X / Emm velocity builders.
 * CAN 2.0 extended DATA frames, fixed protocol check byte 0x6B.
 * Motor IDs on this chassis are 1..4; only mc_sync uses broadcast ID zero. */
typedef struct { uint32_t id; uint8_t dlc; uint8_t data[8]; } mc_frame_t;
typedef enum {
    MC_REPLY_ACK = 1, MC_REPLY_FLAGS, MC_REPLY_SPEED,
    MC_REPLY_VOLTAGE, MC_REPLY_VERSION, MC_REPLY_POSITION
} mc_reply_kind_t;
typedef struct {
    uint8_t id, opcode;
    mc_reply_kind_t kind;
    uint8_t status, flags;
    int32_t value;
    int64_t position; /* 0x36 signed magnitude: Emm 65536 units per revolution */
    uint16_t firmware, hardware;
} mc_reply_t;

/* Positive raw means CW (wire direction 0), negative means CCW (1).
 * signed_raw is 0.1 RPM, not RPM or mm/s. 200 = 20.0 RPM.
 * X physical limit here is 30000 raw = 3000 RPM. Vehicle code MUST impose
 * its lower commissioned limit. Acceleration is RPM/s, not Emm's byte index.
 * Failures leave no valid transmit frame (dlc=0). */
bool mc_velocity_x(mc_frame_t *out, uint8_t id, int32_t signed_raw,
                   uint16_t accel_rpm_s, bool sync);
/* Emm / EmmTurbo ONLY: wire value is whole RPM when S_Vel_IS is Disable.
 * When enabled, 10 wire units = 1 RPM. The caller selects the menu scale.
 * EmmTurbo requires firmware/menu support for speeds above the manual's 3000;
 * 5000 cap follows supplied Emm_V5.c example, not a verified motor ability.
 * accel is the Emm 0..255 index, NOT RPM/s (zero bypasses driver ramp). */
bool mc_velocity_emm(mc_frame_t *out, uint8_t id, int32_t signed_rpm,
                     uint8_t accel, bool sync);
bool mc_enable(mc_frame_t *out, uint8_t id, bool enabled, bool sync);
bool mc_stop(mc_frame_t *out, uint8_t id);
bool mc_sync(mc_frame_t *out);
/* Read-only whitelist: 0x1F version, 0x24 bus mV, 0x35 signed speed,
 * 0x36 actual multiturn position, 0x3A enable/stall flags. No EEPROM writes. */
bool mc_read(mc_frame_t *out, uint8_t id, uint8_t opcode);
/* Caller MUST reject standard or remote CAN frames before this function.
 * This whitelist has only single-frame responses; packet index must be 0.
 * value for speed is the signed wire value: X=0.1 RPM, Emm=RPM (manual p71).
 * The caller applies its explicitly selected firmware profile. Voltage=mV.
 * ACK status 02 alone
 * confirms acceptance; 9F is a completion notification, not acceptance of
 * a new command. 12/22 mean a limit/origin condition, not ordinary success. */
bool mc_parse_reply(const mc_frame_t *frame, mc_reply_t *out);
bool mc_ack_accepted(const mc_reply_t *reply);
#endif
