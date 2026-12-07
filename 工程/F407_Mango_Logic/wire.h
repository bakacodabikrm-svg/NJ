#ifndef MANGO_WIRE_H
#define MANGO_WIRE_H
#include <stdint.h>
#include <stdbool.h>
enum { WIRE_SIZE=30, WIRE_VERSION=2 };
typedef enum { V_SCOUT=1,V_RECHECK,V_GRIP,V_DETACH,V_RELEASE,V_APPROACH,V_AT_FRUIT,
               V_PC_PICK,V_PC_ACK,V_STOP_REQUEST,V_MOTION,V_JOB_RESULT,V_CANCEL_REQUEST,V_JOB_QUERY,
               V_BENCH_STOP, V_ROW_STATE,V_ROW_READY,V_ROW_PLAN,V_ROW_PICK,
               V_ROW_SKIP,V_ROW_QUERY,V_ROW_RECEIPT,V_ROW_STATE_RIGHT_TRIGGER,
               V_ROW_READY_RIGHT,V_ROW_OBSERVE_RIGHT,V_ROW_CLEAR_RIGHT,V_ROW_BRAKE_RIGHT,
               V_ROW_JOG_STATE,V_ROW_JOG_PLAN,V_ROW_RETARGET,V_ROW_FINE,V_ROW_SERVO_STATE,
               V_ROW_QUEUE_PICK } VisionOp;
typedef enum { V_REQUEST,V_UNKNOWN,V_TARGET,V_GRIPPED,V_DETACHED,V_ATTACHED,V_RELEASED,
               V_TARGET_AT_BOTTOM,V_IN_JAW,V_RECEIVED_ONLY,V_PICK_STARTED,V_PICK_BUSY,
               V_PICK_INVALID,V_PICK_NOT_READY,V_PICK_OLD,V_MARK_LENGTH } VisionStatus;
typedef struct {
    uint8_t op,side,status;
    uint32_t job,seq;
    /* Coordinates use body X forward, Y left, Z up (mm). ROW_PLAN instead carries
       the stop, the image-time progress and their signed difference (mm). */
    int16_t xyz[3],claw[3];
    uint16_t age_ms;
} VisionPacket;
typedef struct { uint8_t data[WIRE_SIZE],used; } VisionParser;
void wire_encode(uint8_t out[WIRE_SIZE],const VisionPacket *p);
bool wire_feed(VisionParser *parser,uint8_t byte,VisionPacket *result);
#endif
