#ifndef MANGO_ROW_WIRE_H
#define MANGO_ROW_WIRE_H
#include "wire.h"

typedef enum { RW_IDLE, RW_SCOUT, RW_APPROACH, RW_STATION, RW_PICKING,
               RW_DONE, RW_FAULT, RW_WAIT } RowPhase;
typedef enum { RW_ACCEPTED=1, RW_BUSY, RW_INVALID, RW_STALE, RW_NOT_READY,
               RW_SUCCESS, RW_EMPTY, RW_SKIPPED, RW_HARD_FAULT, RW_UNKNOWN } RowReply;
typedef struct {
    uint32_t run_id, target_id, board_ms, station_since;
    int32_t s_mm, route_mm;
    int16_t v_mm_s, yaw10;
    int8_t direction;
    uint8_t phase;
    bool pose_valid, right_trigger, auto_pick_jog, servo_enabled;
} RowSnapshot;
typedef struct {
    bool (*plan)(uint32_t target,int32_t s_mm);
    bool (*pick)(uint8_t mark,uint16_t length_dmm,uint16_t lift_deg,uint32_t now);
    bool (*skip)(void);
    bool (*ready)(void);
    void (*send)(const VisionPacket *);
    bool (*retarget)(int32_t stop,uint8_t lean_mm);
    bool (*fine)(int32_t stop);
} RowWireIO;
typedef struct {
    uint32_t id, servo_frame;
    int32_t stop, observed_s, servo_stop;
    int16_t extension, lift_deg;
    uint8_t mark, result, servo_op, servo_lean;
    uint32_t pick_frame;
    uint16_t queued_extension, queued_lift_deg;
    uint8_t queued_mark;
} RowTarget;
typedef struct {
    uint32_t run_id, high_water;
    RowTarget active, finished[8];
    uint8_t next;
} RowWire;
void row_wire_begin(RowWire *wire,uint32_t run);
void row_wire_publish(const RowWireIO *io,const RowSnapshot *s);
bool row_wire_request(RowWire *wire,const RowWireIO *io,const RowSnapshot *s,const VisionPacket *p);
void row_wire_finish(RowWire *wire,const RowWireIO *io,uint32_t id,RowReply result);
void row_wire_station_pick(RowWire *wire,const RowWireIO *io,const RowSnapshot *station);
#endif
