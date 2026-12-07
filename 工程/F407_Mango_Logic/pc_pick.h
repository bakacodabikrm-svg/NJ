#ifndef MANGO_PC_PICK_H
#define MANGO_PC_PICK_H
#include "wire.h"

/* Packet.side selects the physical group: 0 = ID1/3/5, 1 = ID2/4/6.
 * xyz = fruit centre in body mm. claw = {height mark, absolute extension in
 * tenths of a mm from the inner stop, taught jaw height in body mm}. */
typedef struct {
    VisionPacket last[2];
    uint8_t result[2];
} PcPickReceiver;
static inline uint16_t pick_height_cw_deg(unsigned mark){
    return mark==1?1000u:(mark==2?11000u:0u);
}
typedef uint8_t (*PcPickSubmit)(void *controller,const VisionPacket *target,uint32_t now);
typedef void (*PcPickWrite)(void *uart,const char *line);
typedef struct {
    void *uart;
    PcPickWrite write;
    void *controller;
    PcPickSubmit submit;
} PcPickPort;

VisionPacket pc_pick_receive(PcPickReceiver *receiver,const VisionPacket *target,uint32_t now,
                             bool available,void *controller,PcPickSubmit submit);
/* Foreground, one complete console line without CR/LF. Other commands pass through. */
bool pc_pick_line(PcPickReceiver *receiver,const PcPickPort *port,const char *line,
                  uint32_t now,bool available);
#endif
