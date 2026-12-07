#include "pc_pick.h"
#include <string.h>

static int nibble(char c){
    if(c>='0'&&c<='9')return c-'0';
    if(c>='a'&&c<='f')return c-'a'+10;
    if(c>='A'&&c<='F')return c-'A'+10;
    return -1;
}

VisionPacket pc_pick_receive(PcPickReceiver *r,const VisionPacket *p,uint32_t now,
                             bool available,void *controller,PcPickSubmit submit){
    VisionPacket ack=*p;
    ack.op=V_PC_ACK;ack.status=V_PICK_INVALID;
    if(p->op!=V_PC_PICK||p->side>1||!p->job||p->seq!=p->job||
       (p->status!=V_TARGET&&p->status!=V_TARGET_AT_BOTTOM&&p->status!=V_MARK_LENGTH)||
       (p->claw[0]!=1&&p->claw[0]!=2)||p->claw[1]<0||
       p->claw[1]>2000)return ack;
    if(p->status==V_MARK_LENGTH && (p->xyz[0]||p->xyz[1]||p->xyz[2]||p->claw[2]))return ack;
    VisionPacket *last=&r->last[p->side];
    if(last->job==p->job){
        if(last->status==p->status && !memcmp(last->xyz,p->xyz,sizeof p->xyz) &&
           !memcmp(last->claw,p->claw,sizeof p->claw))ack.status=r->result[p->side];
        return ack;
    }
    if(p->job<last->job||p->age_ms>5000){ack.status=V_PICK_OLD;return ack;}
    if(!available)ack.status=V_PICK_BUSY;
    else if(!submit)ack.status=V_RECEIVED_ONLY;
    else ack.status=submit(controller,p,now);
    *last=*p;r->result[p->side]=ack.status;
    return ack;
}

bool pc_pick_line(PcPickReceiver *r,const PcPickPort *port,const char *line,uint32_t now,bool available){
    if(strncmp(line,"pick ",5))return false;
    VisionParser parser={0};
    VisionPacket p;
    bool valid=false;
    if(strlen(line+5)==2*WIRE_SIZE){
        for(unsigned i=0;i<WIRE_SIZE;i++){
            int hi=nibble(line[5+2*i]),lo=nibble(line[6+2*i]);
            if(hi<0||lo<0)break;
            valid=wire_feed(&parser,(uint8_t)(hi*16+lo),&p);
        }
    }
    if(!valid||p.op!=V_PC_PICK){port->write(port->uart,"PICK ERROR FRAME\r\n");return true;}
    VisionPacket ack=pc_pick_receive(r,&p,now,available,port->controller,port->submit);
    uint8_t raw[WIRE_SIZE];
    char reply[6+2*WIRE_SIZE+3]="pick! ";
    static const char digits[]="0123456789abcdef";
    wire_encode(raw,&ack);
    for(unsigned i=0;i<WIRE_SIZE;i++){
        reply[6+2*i]=digits[raw[i]>>4];reply[7+2*i]=digits[raw[i]&15];
    }
    memcpy(reply+6+2*WIRE_SIZE,"\r\n",3);
    port->write(port->uart,reply);
    return true;
}
