#ifndef COURSE_X5_STATION_H
#define COURSE_X5_STATION_H
#include "wire.h"

/* All calls run in foreground. The application services CAN1/CAN2 separately. */
typedef struct {
    uint32_t job;
    uint16_t extension;
    uint8_t mark, result;
    bool submitted,bench,cancelled;
} X5Job;
typedef struct {
    X5Job current, history[8];
    uint32_t opened_ms,bench_arm_ms;
    uint8_t history_next;
    bool bench_armed;
} X5Station;
typedef struct {
    VisionPacket motion;
    bool can_stop, settled, can_bench;
} X5Feedback;
typedef struct {
    void (*send)(const VisionPacket *p);
    void (*stop_base)(void);
    bool (*start_arm)(uint8_t mark,uint16_t extension,uint32_t now);
    void (*abort_arm)(void);
} X5Callbacks;
bool x5_bench_arm(X5Station *s,uint32_t now,bool eligible);
bool x5_bench_locked(const X5Station *s);
void x5_bench_cancel(X5Station *s,const X5Callbacks *io);
typedef struct { bool tracking,direct; uint32_t since,last; } X5GyroStill;
bool x5_gyro_still(X5GyroStill *s,bool quiet,bool direct,uint32_t sample_ms);
void x5_request(X5Station *s,const X5Callbacks *io,const VisionPacket *request,
                const X5Feedback *feedback,uint32_t now);
VisionPacket x5_motion(const X5Station *s,const X5Feedback *feedback);
void x5_station_tick(X5Station *s,const X5Callbacks *io,uint32_t now,bool busy,bool fault);
void x5_station_abort(X5Station *s,const X5Callbacks *io);
#endif
