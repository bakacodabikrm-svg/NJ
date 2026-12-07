/* Nonblocking port of the ID1/3/5 front_pick sequence and ZDT X wire format.
 * Feedback angles always use 0.1 degree; position commands use the individual
 * drive's 0x1A precision setting. No motor command is sent during initialization. */
#include "upper_pick.h"
#include <stdio.h>
#include <string.h>

enum { LIFT, SLIDE, JAW, AXES };
enum { AXIS_MASK = 7, CHECK = 0x6b };
enum Phase { IDLE, STOW_CHECK, PREFLIGHT, APPROACH, OPEN, OPEN_PARK, EXTEND, CLOSE, PULL, RETRACT,
             UNLOAD, RELEASE, PARK, EMPTY_RETRACT, DONE, STOPPING, FAILED };
enum Work { CHECK_SLIDE, CHECK_AXIS, CONFIGURE, SAMPLE, MOVE, STOP_ACK, STOP_SPEED, STOP_CURRENT, DISABLE_JAW, CLEAR_STALL, ENABLE_DRIVE };
typedef struct { uint32_t id; uint8_t len, bytes[8]; } UpperFrame;
/* bxCAN TSR has one four-bit completion result every eight bits, one per mailbox. */
typedef struct { uint8_t pending; bool isolated, failed, no_ack, unknown; } TxTrace;
enum { TX_COMPLETE=1u, TX_OK=2u, TX_ERROR=8u, BUS_OFF=4u, LEC_MASK=0x70u, LEC_ACK=0x30u };

#ifdef UPPER_PICK_HOST_TEST
extern bool upper_test_bus_init(void);
extern bool upper_test_tx_ready(unsigned count);
extern int upper_test_tx(UpperFrame *f);
extern uint32_t tx_status(void);
extern uint32_t bus_error(void);
extern void mark_lec(void);
extern int upper_test_rx(UpperFrame *f);
extern void upper_test_cancel_tx(void);
#define bus_init upper_test_bus_init
#define tx_ready upper_test_tx_ready
#define tx upper_test_tx
#define rx upper_test_rx
#define cancel_tx upper_test_cancel_tx
#else
#include "stm32f4xx_hal.h"
static CAN_HandleTypeDef can2;
static uint32_t tx_status(void) { return CAN2->TSR; }
static uint32_t bus_error(void) { return CAN2->ESR; }
/* RM0090: LEC=111 is the software marker, replaced by the next bus event. */
static void mark_lec(void) { CAN2->ESR=CAN_ESR_LEC; }
static bool bus_init(void) {
    GPIO_InitTypeDef pins = {0};
    CAN_FilterTypeDef filter = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_CAN1_CLK_ENABLE(); /* Master clock for bxCAN's shared filter RAM. */
    __HAL_RCC_CAN2_CLK_ENABLE();
    pins.Pin = GPIO_PIN_12 | GPIO_PIN_13;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_PULLUP;
    pins.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pins.Alternate = GPIO_AF9_CAN2;
    HAL_GPIO_Init(GPIOB, &pins);
    can2.Instance = CAN2;
    can2.Init.Mode = CAN_MODE_NORMAL;
    can2.Init.Prescaler = 6;
    can2.Init.SyncJumpWidth = CAN_SJW_1TQ;
    can2.Init.TimeSeg1 = CAN_BS1_11TQ;
    can2.Init.TimeSeg2 = CAN_BS2_2TQ;
    can2.Init.AutoBusOff = ENABLE;
    can2.Init.TransmitFifoPriority = ENABLE;
    if (HAL_CAN_Init(&can2) != HAL_OK) return false;
    filter.FilterBank = filter.SlaveStartFilterBank = 14;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO1;
    filter.FilterActivation = ENABLE;
    filter.FilterIdLow = CAN_ID_EXT;
    filter.FilterMaskIdLow = CAN_ID_EXT | CAN_RTR_REMOTE;
    return HAL_CAN_ConfigFilter(&can2, &filter) == HAL_OK && HAL_CAN_Start(&can2) == HAL_OK;
}
static bool tx_ready(unsigned count) {
    return !(CAN2->ESR & CAN_ESR_BOFF) && HAL_CAN_GetTxMailboxesFreeLevel(&can2) >= count;
}
static void cancel_tx(void) {
    HAL_CAN_AbortTxRequest(&can2, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
}
static int tx(UpperFrame *f) {
    CAN_TxHeaderTypeDef h = {0};
    uint32_t box;
    h.IDE = CAN_ID_EXT;
    h.RTR = CAN_RTR_DATA;
    h.ExtId = f->id;
    h.DLC = f->len;
    return HAL_CAN_AddTxMessage(&can2, &h, f->bytes, &box) == HAL_OK ? (int)box : 0;
}
static int rx(UpperFrame *f) {
    CAN_RxHeaderTypeDef h;
    if (!HAL_CAN_GetRxFifoFillLevel(&can2, CAN_RX_FIFO1)) return 0;
    if (HAL_CAN_GetRxMessage(&can2, CAN_RX_FIFO1, &h, f->bytes) != HAL_OK) return -1;
    f->id = h.ExtId;
    f->len = (uint8_t)h.DLC;
    return (h.IDE == CAN_ID_EXT && h.RTR == CAN_RTR_DATA && h.DLC <= 8) ? 1 : -1;
}
#endif

typedef struct {
    int32_t q, target, speed; /* 0.1 degree and 0.1 rpm. */
    uint16_t ma, mv, command_scale;
    uint8_t flags, home, boot_marker;
    bool watching;
    int32_t goal, progress_q;
    uint32_t progress_at, started, q_at, ma_at;
} Drive;
typedef struct {
    bool pending;
    enum Work work;
    uint8_t axis, op, size, part, reply[17];
    uint8_t args[15], args_length;
    uint32_t sent;
    TxTrace tx;
} Transfer;
static const uint8_t ids[AXES] = {1,3,5};
static const uint8_t feedback[] = {0x36,0x33,0x35,0x27,0x24,0x3b,0x3a};
static const uint8_t preflight[] = {0x1a,0x22,0x36,0x33,0x35,0x27,0x24,0x3b,0x3a};
static const uint8_t stow_queries[] = {0x36,0x33,0x35,0x3b,0x3a};
static const uint8_t axis_queries[] = {0x36,0x33,0x35,0x27,0x24,0x3a,0x3b,0x1f};
static const uint8_t stop_args[] = {0x98,0};
static struct {
    bool ready, fault, touched, grip_pending, grip_settling, contact, open_with_lift;
    bool row_pick, rolling, empty, stowed, require_stow_after_link_fault;
    enum Phase phase;
    Drive drive[AXES];
    Transfer request;
    uint32_t now, since, progress, contact_at, grip_issue_at, settle_at;
    int32_t height, stroke, preextend, contact_q, settle_q, start_q;
    uint8_t axis, field, commands, stop_burst, stop_level[AXES];
    uint8_t recover_step, recover_attempts[AXES];
    uint8_t voltage_fault_id;
    uint16_t voltage_fault_mv;
    const char *error;
} p, before_inspect;
static uint32_t step_sequence;
static bool step_ready, end_reported;
static struct {
    uint32_t sent, ack, observed, seq;
    int32_t q[AXES],goal;
    uint16_t ma[AXES];
    uint8_t id,op,args[15],size;
    const char *phase;
} latest_step;

bool upper_pick_take_step(char *out,size_t capacity,uint32_t run,uint32_t token) {
    if (!step_ready) {
        if (!p.row_pick || end_reported || (p.phase!=DONE && p.phase!=FAILED) || !run || !token) return false;
        end_reported=true;
        int n=snprintf(out,capacity,"ARMEND run=%lu token=%lu seq=%lu ms=%lu state=%s\r\n",
            (unsigned long)run,(unsigned long)token,(unsigned long)step_sequence,(unsigned long)p.now,
            p.phase==FAILED ? "fault" : p.empty ? "empty" : "done");
        return n>0 && (size_t)n<capacity;
    }
    step_ready=false;
    if (!run || !token) return false;
    static const char digits[]="0123456789abcdef";
    char hex[31];
    for (unsigned i=0;i<latest_step.size;++i) {
        hex[2*i]=digits[latest_step.args[i]>>4];
        hex[2*i+1]=digits[latest_step.args[i]&15];
    }
    hex[2u*latest_step.size]=0;
    int length=snprintf(out,capacity,"ARMSTEP run=%lu token=%lu seq=%lu phase=%s id=%u op=%02X sent=%lu ack=%lu obs=%lu q10=%ld/%ld/%ld ma=%u/%u/%u goal10=%ld args=%s\r\n",
        (unsigned long)run,(unsigned long)token,(unsigned long)latest_step.seq,latest_step.phase,
        latest_step.id,latest_step.op,(unsigned long)latest_step.sent,(unsigned long)latest_step.ack,
        (unsigned long)latest_step.observed,(long)latest_step.q[0],(long)latest_step.q[1],(long)latest_step.q[2],
        latest_step.ma[0],latest_step.ma[1],latest_step.ma[2],(long)latest_step.goal,hex);
    return length>0 && (size_t)length<capacity;
}
static bool inspecting;
static uint8_t inspect_node;
static struct {
    Drive drive;
    uint32_t firmware;
    uint8_t failed_op;
    const char *error;
} diagnostic;
static struct {
    Drive slide;
    uint8_t received, failed_op;
    const char *error;
} stow;

void upper_pick_stow_report(char *out,size_t capacity) {
    char values[5][16]={"NA","NA","NA","NA","NA"};
    const Drive *s=&stow.slide;
    if (stow.received>0) snprintf(values[0],sizeof values[0],"%ld",(long)s->q);
    if (stow.received>1) snprintf(values[1],sizeof values[1],"%ld",(long)s->target);
    if (stow.received>2) snprintf(values[2],sizeof values[2],"%ld",(long)s->speed);
    if (stow.received>3) snprintf(values[3],sizeof values[3],"%02X",s->home);
    if (stow.received>4) snprintf(values[4],sizeof values[4],"%02X",s->flags);
    bool all=stow.received==sizeof stow_queries;
    bool angle=s->q < -20 || s->q>20, target=s->target < -30 || s->target>30;
    bool speed=s->speed < -10 || s->speed>10;
    snprintf(out,capacity,"ID3 q10=%s target10=%s rpm10=%s 3A=%s 3B=%s op=%02X result=%s%s%s%s%s%s%s%s%s",
             values[0],values[1],values[2],values[4],values[3],stow.failed_op,
             stow.error ? stow.error : !all ? "INCOMPLETE" :
             !angle && !target && !speed && (s->flags&15)==3 && s->home==3 ? "STOWED" : "NOT_STOWED",
             all && angle ? " ANGLE" : "",all && target ? " TARGET" : "",all && speed ? " SPEED" : "",
             all && !(s->flags&1) ? " DISABLED" : "",all && !(s->flags&2) ? " NOT_ARRIVED" : "",
             all && (s->flags&4) ? " STALL" : "",all && (s->flags&8) ? " STALL_PROTECT" : "",
             all && s->home!=3 ? " HOME_FLAGS" : "");
}
static int32_t magnitude(int32_t a) { return a < 0 ? -a : a; }
static uint32_t uint_be(const uint8_t *b, unsigned n) {
    uint32_t value = 0;
    for (unsigned i=0; i<n; ++i) value = (value << 8) | b[i];
    return value;
}
static void put16(uint8_t *b, uint16_t v) { b[0]=(uint8_t)(v>>8); b[1]=(uint8_t)v; }
static void put32(uint8_t *b, uint32_t v) { put16(b,(uint16_t)(v>>16)); put16(b+2,(uint16_t)v); }
static void enter(enum Phase ph) {
    p.phase=ph; p.since=p.now; p.axis=p.field=p.commands=0;
}
bool upper_pick_busy(void) { return p.phase!=IDLE && p.phase!=DONE && p.phase!=FAILED; }
bool upper_pick_fault(void) { return p.fault; }
void upper_pick_voltage_fault(uint8_t *id,uint16_t *mv) {
    /* Read-only inspection temporarily borrows the state machine. */
    *id=inspecting ? before_inspect.voltage_fault_id : p.voltage_fault_id;
    *mv=inspecting ? before_inspect.voltage_fault_mv : p.voltage_fault_mv;
}
bool upper_pick_stowed(void) { return !upper_pick_busy() && !p.fault && p.stowed; }
bool upper_pick_empty(void) { return p.phase==DONE && p.empty && p.stowed; }
const char *upper_pick_phase(void) {
    static const char *const phases[]={"IDLE","STOW_CHECK","PREFLIGHT","APPROACH","OPEN","OPEN_PARK","EXTEND","GRIP",
        "PULL","RETRACT","UNLOAD","RELEASE","PARK","EMPTY_RETRACT","DONE","STOPPING","FAULT"};
    if (p.phase==FAILED) return p.error;
    if (p.phase==APPROACH && p.preextend) return "LIFT_PREEXTEND";
    if (p.phase==APPROACH && p.open_with_lift) return "LIFT_OPEN";
    return phases[p.phase];
}
bool upper_pick_init(void) {
    p.ready=bus_init();
    if (!p.ready) { p.fault=true; p.phase=FAILED; p.error="CAN2_INIT"; }
    return p.ready;
}
static bool start_at(int32_t height,uint16_t length,uint32_t now) {
    if (!p.ready || upper_pick_busy() || length>2000) return false;
    memset(&p,0,sizeof(p));
    p.ready=true; p.now=p.progress=now;
    step_sequence=0; step_ready=false; end_reported=false;
    p.height=height; /* All geometry in tenths of one degree. */
    p.stroke=(int32_t)length*61;
    enter(PREFLIGHT);
    return true;
}
bool upper_pick_start(uint8_t mark,uint16_t length,uint32_t now) {
    return (mark==1 || mark==2) && start_at(mark==1 ? 10000 : 105000,length,now);
}
bool upper_pick_start_row_at(uint8_t mark,uint16_t length,uint16_t lift_deg,uint32_t now) {
    if (mark!=3) return lift_deg==0 && upper_pick_start_row(mark,length,now);
    if (lift_deg<1000 || lift_deg>11000 || !start_at((int32_t)lift_deg*10,length,now)) return false;
    p.row_pick=true;
    return true;
}
bool upper_pick_start_row(uint8_t mark,uint16_t length,uint32_t now) {
    if (!upper_pick_start(mark,length,now)) return false;
    p.row_pick=true;
    return true;
}
bool upper_pick_start_rolling(uint8_t mark,uint16_t length,uint16_t lift_deg,uint32_t now) {
    if (!upper_pick_start_row_at(mark,length,lift_deg,now)) return false;
    p.rolling=true;
    return true;
}
static bool arrived(unsigned a,int32_t goal);
bool upper_pick_clear_to_cruise(void) {
    if (!p.ready || p.fault) return false;
    if (p.phase==RETRACT || p.phase==EMPTY_RETRACT) return magnitude(p.drive[SLIDE].q)<=40*610;
    return (p.phase==UNLOAD && arrived(SLIDE,0)) || p.phase==RELEASE || p.phase==PARK || p.phase==DONE;
}
static void start_stow_check(uint32_t now) {
    bool require_stow=p.require_stow_after_link_fault;
    memset(&stow,0,sizeof stow);
    memset(&p,0,sizeof p);
    p.require_stow_after_link_fault=require_stow;
    p.ready=true; p.now=p.progress=now;
    enter(STOW_CHECK);
}
bool upper_pick_rearm_stow(void) {
    if (!p.ready || inspecting || upper_pick_busy()) return false;
    if (!p.fault) return true;
    p.fault=false; p.stowed=false; p.error=NULL; p.require_stow_after_link_fault=false;
    enter(IDLE);
    return true;
}
bool upper_pick_check_stowed(uint32_t now) {
    if (!p.ready || upper_pick_busy() || p.fault) return false;
    start_stow_check(now);
    return true;
}
bool upper_pick_inspect_stow(uint32_t now) {
    if (!p.ready || upper_pick_busy() || inspecting) return false;
    before_inspect=p; /* Restore the previous completed cycle or latched fault after reading. */
    inspecting=true;
    start_stow_check(now);
    return true;
}
bool upper_pick_inspect_axis(uint8_t node,uint32_t now) {
    if (node<1 || node>6 || !upper_pick_inspect_stow(now)) return false;
    inspect_node=node;
    memset(&diagnostic,0,sizeof diagnostic);
    return true;
}
void upper_pick_axis_report(char *out,size_t capacity) {
    const Drive *d=&diagnostic.drive;
    if (diagnostic.error) {
        snprintf(out,capacity,"result=%s op=%02X",diagnostic.error,diagnostic.failed_op);
    } else {
        snprintf(out,capacity,"result=OK q10=%ld target10=%ld rpm10=%ld ma=%u mv=%u flags=%02X home=%02X fw=%lX",
                 (long)d->q,(long)d->target,(long)d->speed,d->ma,d->mv,d->flags,d->home,
                 (unsigned long)diagnostic.firmware);
    }
}
static void fail(const char *reason) {
    if (p.fault) return;
    p.require_stow_after_link_fault=p.phase==STOW_CHECK && !p.touched &&
        (!strcmp(reason,"CAN2_NO_ACK") || !strcmp(reason,"CAN2_TIMEOUT"));
    if (inspect_node) {
        diagnostic.failed_op=axis_queries[p.field];
        diagnostic.error=reason;
    } else if (p.phase==STOW_CHECK) {
        stow.failed_op=stow_queries[p.field];
        stow.error=reason;
    }
    p.fault=true; p.error=reason;
    cancel_tx();
    p.request.pending=false;
    if (p.touched) {
        enter(STOPPING);
        p.stop_burst=AXIS_MASK;
    } else enter(FAILED);
    p.progress=p.now;
}
void upper_pick_abort(void) {
    if (upper_pick_busy() && !p.fault) fail("CANCELLED");
}
static void collect_tx(TxTrace *trace,uint32_t tsr,uint32_t esr) {
    for (unsigned box=0; box<3; ++box) {
        unsigned bit=1u<<box, status=(tsr>>(box*8u))&15u;
        if (!(trace->pending&bit) || !(status&TX_COMPLETE)) continue;
        trace->pending&=(uint8_t)~bit;
        if (!(status&TX_OK)) {
            trace->failed=true;
            if ((status&TX_ERROR) && trace->isolated && (esr&LEC_MASK)==LEC_ACK) trace->no_ack=true;
        }
    }
}
static const char *timeout_reason(TxTrace *trace) {
    uint32_t tsr=tx_status(), esr=bus_error();
    collect_tx(trace,tsr,esr);
    if (esr&BUS_OFF) return "CAN2_BUS_OFF";
    if (trace->no_ack) return "CAN2_NO_ACK";
    if (trace->failed) return "CAN2_TX_ERROR";
    if (trace->pending || trace->unknown) return "CAN2_TX_UNCONFIRMED";
    return "CAN2_TIMEOUT"; /* All fragments transmitted, no complete drive reply. */
}
/* Each fragment repeats the opcode. Remaining arguments and final 6B are
 * distributed seven bytes per increasing extended ID, as in arm_usbcan.exchange. */
static int write_frames(unsigned axis,uint8_t op,const uint8_t *args,unsigned count,TxTrace *trace) {
    unsigned parts=(count+7)/7;
    if (!tx_ready(parts)) return 0;
    if (trace) {
        memset(trace,0,sizeof *trace);
        trace->isolated=((tx_status()>>26)&7u)==7u;
        if (trace->isolated) mark_lec();
    }
    for (unsigned i=0; i<parts; ++i) {
        UpperFrame f={0};
        f.id=((uint32_t)(inspect_node ? inspect_node : ids[axis])<<8)|i;
        f.bytes[0]=op;
        unsigned offset=i*7, n=count+1-offset;
        if (n>7) n=7;
        for (unsigned j=0;j<n;++j)
            f.bytes[j+1]=offset+j==count ? CHECK : args[offset+j];
        f.len=(uint8_t)(n+1);
        if (trace && trace->pending) collect_tx(trace,tx_status(),bus_error());
        int mailbox=tx(&f);
        if (!mailbox) return -1;
        if (trace) {
            /* HAL may reuse a mailbox that completed between the snapshot and TXRQ.
             * Its previous result has then been overwritten; never guess success. */
            if (trace->pending&mailbox) trace->unknown=true;
            trace->pending|=(uint8_t)mailbox;
        }
    }
    return 1;
}
static void begin(enum Work work,unsigned axis,uint8_t op,const uint8_t *args,unsigned count) {
    int sent=write_frames(axis,op,args,count,&p.request.tx);
    if (sent==0) return;
    if (work==MOVE) p.touched=true; /* Includes a partial transfer, never retry a move. */
    if (sent<0) { fail("CAN2_SEND"); return; }
    Transfer *t=&p.request;
    t->work=work; t->axis=(uint8_t)axis; t->op=op; t->sent=p.now;
    if (work==MOVE && p.row_pick && count<=sizeof t->args) {
        t->args_length=(uint8_t)count;
        memcpy(t->args,args,count);
    } else t->args_length=0;
    t->size=t->part=0; t->pending=true;
}
static bool decode(unsigned a,uint8_t op,const uint8_t *b,unsigned n) {
    Drive *d=&p.drive[a]; uint32_t v;
    switch (op) {
    case 0x1a:
        if (n!=1 && n!=2) return false;
        v=uint_be(b,n);
        if ((v & (2|4|16))!=4) return false;
        d->command_scale=(v&128) ? 100 : 10; break;
    case 0x22: return n==15 && b[0]==2 && b[1]==(a==JAW ? 0 : 1) && b[14]==1;
    case 0x36: case 0x33: case 0x35:
        if (n!=(op==0x35 ? 3u : 5u) || b[0]>1) return false;
        v=uint_be(b+1,n-1);
        if (v>2000000u) return false; /* Guard arithmetic on invalid signed-magnitude frames. */
        { int32_t s=b[0] ? -(int32_t)v : (int32_t)v;
          if (op==0x36) { d->q=s; d->q_at=p.now; } else if (op==0x33) d->target=s; else d->speed=s; }
        break;
    case 0x27: case 0x24:
        if (n!=2) return false;
        if (op==0x24) d->mv=(uint16_t)uint_be(b,n); else { d->ma=(uint16_t)uint_be(b,n); d->ma_at=p.now; }
        break;
    case 0x3a: case 0x3b:
        if (n!=1) return false;
        if (op==0x3a) d->flags=b[0]; else d->home=b[0];
        break;
    default: return false;
    }
    return true;
}
static bool check_drive(unsigned a,bool initial) {
    Drive *d=&p.drive[a];
    (void)initial;
    if (!(d->flags&1) || (d->flags&12)) { fail("DRIVE_FLAGS"); return false; }
    if ((a==LIFT && (d->q < -30 || d->q > 202030)) ||
        (a==SLIDE && (d->q < -30 || d->q > 122030)) ||
        (a==JAW && (d->q < -35050 || d->q > 1000))) { fail("AXIS_RANGE"); return false; }
    return true;
}
static bool arrived(unsigned a,int32_t goal) {
    const Drive *d=&p.drive[a];
    return magnitude(d->q-goal)<=20 && magnitude(d->target-goal)<=30 &&
           magnitude(d->speed)<=10 && (d->flags&2);
}
static void plan_approach(void) {
    /* front_pick.run(parallel=True): reserve the final 40 mm for the open
     * claw at fruit height. A near-full opening takes priority at the inner end. */
    enum { TENTH_DEG_PER_MM=610, RESERVE_MM=40, PREEXTEND_MM=100 };
    bool aligned=magnitude(p.drive[LIFT].q-p.height)<=10;
    int32_t remaining=p.stroke-RESERVE_MM*TENTH_DEG_PER_MM;
    p.preextend=remaining>0 ? remaining : 0;
    if (p.preextend>PREEXTEND_MM*TENTH_DEG_PER_MM) p.preextend=PREEXTEND_MM*TENTH_DEG_PER_MM;
    int32_t opening=p.drive[JAW].q+35000;
    p.open_with_lift=!aligned && p.drive[JAW].ma<=500 && opening>20 && (!p.preextend || opening>=33000);
    if (aligned || p.open_with_lift) p.preextend=0;
}
/* Goal is measured from power-on home, but send mode 02 relative to the live
 * encoder (identical to the console). Do not resend a position/torque command. */
static void position(unsigned a,int32_t goal) {
    Drive *d=&p.drive[a];
    int32_t delta=goal-d->q;
    if (arrived(a,goal)) { p.commands|=(uint8_t)(1u<<a); return; }
    d->goal=goal; d->progress_q=d->q; d->progress_at=d->started=p.now; d->watching=true;
    uint32_t steps=(uint32_t)magnitude(delta)*d->command_scale/10u;
    uint8_t b[15]={0};
    b[0]=(uint8_t)(delta<0);
    if (a==JAW) {
        if (delta>=0) { p.commands|=(uint8_t)(1u<<a); return; }
        put16(b+1,30000); put32(b+3,steps); b[7]=2; put16(b+9,2000);
        begin(MOVE,a,0xcb,b,11);
    } else {
        unsigned rpm=a==LIFT ? 1800 : 2100, acc=a==LIFT ? 3500 : 4500, dec=a==LIFT ? 2500 : 4000;
        if (a==LIFT && p.phase==APPROACH && magnitude(delta)<=10000) { rpm=300; acc=dec=500; }
        put16(b+1,(uint16_t)acc); put16(b+3,(uint16_t)dec); put16(b+5,(uint16_t)(rpm*10));
        put32(b+7,steps); b[11]=2; put16(b+13,a==LIFT ? 3000 : 1000);
        begin(MOVE,a,0xcd,b,15);
    }
}
static void check_hold(void) {
    (void)0;
}
static void evaluate(void) {
    Drive *jaw=&p.drive[JAW];
    switch (p.phase) {
    case APPROACH:
        if (arrived(LIFT,p.height) && (!p.open_with_lift || arrived(JAW,-35000)) &&
            (!p.preextend || arrived(SLIDE,p.preextend))) enter(p.open_with_lift ? OPEN_PARK : OPEN);
        break;
    case OPEN:
        if (arrived(JAW,-35000)) enter(OPEN_PARK);
        break;
    case OPEN_PARK:
        if (magnitude(jaw->q+35000)<=30 && magnitude(jaw->speed)<=10 && jaw->ma<=500) enter(EXTEND);
        break;
    case EXTEND:
        if (arrived(SLIDE,p.stroke)) { p.start_q=jaw->q; enter(CLOSE); }
        break;
    case CLOSE: {
        int32_t travel=jaw->q-p.start_q;
        if (travel>50 && magnitude(jaw->speed)<=150 && jaw->ma>=1125) {
            if (!p.contact) { p.contact=true; p.contact_at=p.now; }
            else if (p.now-p.contact_at>=75) {
                if (p.now-p.since<=1050 && jaw->ma<=1350 && travel>=35000) {
                    p.empty=true; enter(UNLOAD); break;
                }
                p.contact_q=jaw->q; enter(PULL);
            }
        } else p.contact=false;
        break;
    }
    case PULL: case RETRACT:
        check_hold();
        if (!p.fault && !p.grip_pending) {
            if (p.phase==PULL && arrived(LIFT,p.height+50000)) enter(RETRACT);
            else if (p.phase==RETRACT && arrived(SLIDE,0)) enter(UNLOAD);
        }
        break;
    case UNLOAD:
        if (magnitude(jaw->speed)<=10 && jaw->ma<=500)
            enter(p.empty && !arrived(SLIDE,0) ? EMPTY_RETRACT : RELEASE);
        break;
    case RELEASE:
        if (arrived(JAW,-35000) || (magnitude(jaw->q+35000)<=50 && magnitude(jaw->speed)<=10)) enter(PARK);
        break;
    case PARK:
        if (magnitude(jaw->q+35000)<=30 && magnitude(jaw->speed)<=10 && jaw->ma<=500 && arrived(SLIDE,0)) {
            p.stowed=true; enter(DONE);
        }
        break;
    case EMPTY_RETRACT:
        if (arrived(SLIDE,0)) enter(RELEASE);
        break;
    default: break;
    }
}
static void schedule_motion(void) {
    if (p.phase==APPROACH) {
        if (!(p.commands&(1u<<LIFT))) { position(LIFT,p.height); return; }
        if (p.open_with_lift && !(p.commands&(1u<<JAW))) { position(JAW,-35000); return; }
        if (p.preextend && !(p.commands&(1u<<SLIDE))) { position(SLIDE,p.preextend); return; }
    } else if (!p.commands) {
        static const uint8_t torque[]={0,0x05,0xdc,0x05,0xdc,0,0x75,0x30};
        switch (p.phase) {
        case OPEN: position(JAW,-35000); return;
        case OPEN_PARK: begin(MOVE,JAW,0xfe,stop_args,sizeof stop_args); return;
        case EXTEND: position(SLIDE,p.stroke); return;
        case CLOSE:
            p.drive[JAW].watching=false; /* The jaw is about to leave the position loop. */
            begin(MOVE,JAW,0xc5,torque,sizeof torque); return;
        case PULL: position(LIFT,p.height+50000); return;
        case EMPTY_RETRACT: case RETRACT: position(SLIDE,0); return;
        case UNLOAD: begin(MOVE,JAW,0xfe,stop_args,sizeof stop_args); return;
        case RELEASE: position(JAW,-35000); return;
        case PARK: begin(MOVE,JAW,0xfe,stop_args,sizeof stop_args); return;
        default: break;
        }
    }
    begin(SAMPLE,p.axis,feedback[p.field],NULL,0);
}
/* Broadcast the three independent stop requests before waiting for any one
 * reply. Then explicitly acknowledge a stop and measure zero rpm on each
 * axis. A silent node cannot starve the others or unlock the chassis. */
static void schedule_stop(void) {
    if (p.stop_burst) {
        for (unsigned a=0;a<AXES;++a) if (p.stop_burst&(1u<<a)) {
            if (write_frames(a,0xfe,stop_args,2,NULL)<=0) return;
            p.stop_burst&=(uint8_t)~(1u<<a);
        }
        return;
    }
    if (p.stop_level[0]==4 && p.stop_level[1]==4 && p.stop_level[2]==4) { enter(FAILED); return; }
    if (p.stop_level[p.axis]==4) { p.axis=(uint8_t)((p.axis+1)%AXES); return; }
    static const uint8_t disable[]={0xab,0,0};
    switch (p.stop_level[p.axis]) {
    case 0: begin(STOP_ACK,p.axis,0xfe,stop_args,2); break;
    case 1: begin(STOP_SPEED,p.axis,0x35,NULL,0); break;
    case 2: begin(STOP_CURRENT,p.axis,0x27,NULL,0); break;
    case 3: begin(DISABLE_JAW,JAW,0xf3,disable,sizeof disable); break;
    }
}
static void exchange_error(const char *reason) {
    Transfer *t=&p.request;
    t->pending=false;
    if (p.phase==STOPPING) {
        if (t->axis==JAW && t->work==STOP_ACK) p.stop_level[JAW]=3;
        p.axis=(uint8_t)((p.axis+1)%AXES); p.progress=p.now;
    } else fail(reason);
}
static void complete(const uint8_t *b,unsigned n) {
    Transfer *t=&p.request;
    unsigned a=t->axis;
    t->pending=false; p.progress=p.now;
    switch (t->work) {
    case CHECK_AXIS:
        if (t->op==0x1f) {
            if (!n || n>4) { fail("DRIVE_REPLY"); return; }
            diagnostic.firmware=uint_be(b,n);
        } else if (!decode(SLIDE,t->op,b,n)) { fail("DRIVE_REPLY"); return; }
        if (++p.field==sizeof axis_queries) {
            diagnostic.drive=p.drive[SLIDE];
            enter(IDLE);
        }
        break;
    case CHECK_SLIDE:
        if (!decode(SLIDE,t->op,b,n)) { fail("DRIVE_REPLY"); return; }
        stow.slide=p.drive[SLIDE];
        stow.received=p.field+1u;
        if (++p.field==sizeof stow_queries) {
            const Drive *slide=&p.drive[SLIDE];
            p.stowed=arrived(SLIDE,0) && slide->home==3 && (slide->flags&13)==1;
            if (p.stowed) p.require_stow_after_link_fault=false;
            enter(IDLE);
        }
        break;
    case SAMPLE: case CONFIGURE: {
        bool config=t->work==CONFIGURE;
        unsigned count=config ? sizeof preflight : sizeof feedback;
        if (!decode(a,t->op,b,n)) { fail("DRIVE_REPLY"); return; }
        if (!config) {
            /* Rotate drives for every query. A slow responder never consumes
             * an entire seven-query sample while its partners' feedback ages. */
            if (p.field+1u==count && !check_drive(a,false)) return;
            if (++p.axis==AXES) {
                p.axis=0;
                if (++p.field==count) { p.field=0; evaluate(); }
            }
        } else if (++p.field==count) {
            p.field=0;
            if (((p.drive[a].flags&12) || !(p.drive[a].flags&1)) && p.recover_attempts[a]<2) {
                ++p.recover_attempts[a];
                p.recover_step=(p.drive[a].flags&12) ? 1 : 2;
                break;
            }
            if (!check_drive(a,true)) return;
            if (++p.axis==AXES) {
                p.axis=0;
                plan_approach(); enter(APPROACH);
            }
        }
        break;
    }
    case CLEAR_STALL:
        if (!n) { fail("DRIVE_REPLY"); return; }
        p.recover_step=2;
        break;
    case ENABLE_DRIVE:
        if (n!=1 || b[0]!=2) { fail("DRIVE_REJECT"); return; }
        p.recover_step=0;
        p.field=0;
        break;
    case MOVE:
        if (n!=1 || b[0]!=2) { exchange_error("DRIVE_REJECT"); return; }
        if (p.row_pick && t->args_length && (t->op==0xcd || t->op==0xcb || t->op==0xc5)) {
            /* A single CAN exchange is in flight. The cached feedback is the one
             * available before this command. Report the oldest sample time. */
            uint32_t oldest_age=0;
            for (unsigned i=0;i<AXES;++i) {
                Drive *d=&p.drive[i];
                latest_step.q[i]=d->q; latest_step.ma[i]=d->ma;
                if (t->sent-d->q_at>oldest_age) oldest_age=t->sent-d->q_at;
                if (t->sent-d->ma_at>oldest_age) oldest_age=t->sent-d->ma_at;
            }
            latest_step.observed=t->sent-oldest_age;
            latest_step.sent=t->sent; latest_step.ack=p.now; latest_step.seq=++step_sequence;
            latest_step.id=ids[a]; latest_step.op=t->op; latest_step.goal=p.drive[a].goal;
            latest_step.phase=upper_pick_phase(); latest_step.size=t->args_length;
            memcpy(latest_step.args,t->args,t->args_length);
            step_ready=true;
        }
        p.commands|=(uint8_t)(1u<<a);
        break;
    case STOP_ACK: case DISABLE_JAW:
        if (n!=1 || b[0]!=2) { exchange_error("STOP_REJECT"); return; }
        p.stop_level[a]=1; break;
    case STOP_SPEED:
        if (!decode(a,0x35,b,n)) { exchange_error("STOP_SPEED"); return; }
        p.stop_level[a]=magnitude(p.drive[a].speed)<=10 ? (a==JAW ? 2 : 4) : 0;
        break;
    case STOP_CURRENT:
        if (!decode(a,0x27,b,n)) { exchange_error("STOP_CURRENT"); return; }
        p.stop_level[a]=p.drive[a].ma<=500 ? 4 : 3;
        break;
    }
    if (p.phase==STOPPING) p.axis=(uint8_t)((p.axis+1)%AXES);
}
static void receive(const UpperFrame *f) {
    Transfer *t=&p.request;
    if (!t->pending || f->id>>8!=(inspect_node ? inspect_node : ids[t->axis]) || f->bytes[0]!=t->op) return;
    unsigned part=f->id&255;
    if (part!=t->part || f->len<2 || f->len>8 || (unsigned)t->size+f->len-1>sizeof t->reply) {
        exchange_error("CAN2_FRAMING"); return;
    }
    memcpy(t->reply+t->size,f->bytes+1,f->len-1);
    t->size+=(uint8_t)(f->len-1); ++t->part;
    if (t->op==0x22 && t->size<16 && f->len==8) return;
    if (t->reply[t->size-1]!=CHECK) { exchange_error("CAN2_CHECK"); return; }
    complete(t->reply,t->size-1);
}
static void poll_drive(uint32_t now,bool stopped) {
    if (!p.ready) return;
    p.now=now;
    (void)stopped;
    /* At most one full bxCAN FIFO and one request per foreground tick.
     * Also discard unrelated/stale frames when idle. No HAL_Delay or TX waits. */
    for (unsigned i=0;i<3;++i) {
        UpperFrame f; int got=rx(&f);
        if (!got) break;
        if (got<0) { if (upper_pick_busy()) exchange_error("CAN2_RX"); break; }
        receive(&f);
    }
    if (!upper_pick_busy()) return;
    if (p.request.pending) {
        if (now-p.request.sent>=85) exchange_error(timeout_reason(&p.request.tx));
        return;
    }
    if (p.phase!=STOPPING && now-p.progress>150) {
        exchange_error((bus_error()&BUS_OFF) ? "CAN2_BUS_OFF" : "CAN2_UNAVAILABLE"); return;
    }
    if (p.phase>=APPROACH && p.phase<=EMPTY_RETRACT && now-p.since>10000u) {
        fail("MOTION_TIMEOUT"); return;
    }
    switch (p.phase) {
    case STOW_CHECK:
        if (inspect_node) begin(CHECK_AXIS,SLIDE,axis_queries[p.field],NULL,0);
        else begin(CHECK_SLIDE,SLIDE,stow_queries[p.field],NULL,0);
        break;
    case PREFLIGHT:
        if (p.recover_step==1) { static const uint8_t clr[]={0x52}; begin(CLEAR_STALL,p.axis,0x0e,clr,sizeof clr); }
        else if (p.recover_step==2) { static const uint8_t en[]={0xab,1,0}; begin(ENABLE_DRIVE,p.axis,0xf3,en,sizeof en); }
        else begin(CONFIGURE,p.axis,preflight[p.field],NULL,0);
        break;
    case STOPPING: schedule_stop(); break;
    default: schedule_motion(); break;
    }
}
void upper_pick_step(uint32_t now,bool stopped) {
    poll_drive(now,stopped);
    if (inspecting && !upper_pick_busy()) {
        p=before_inspect;
        inspecting=false;
        inspect_node=0;
    }
}
