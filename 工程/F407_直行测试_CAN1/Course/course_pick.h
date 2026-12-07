#ifndef COURSE_PICK_H
#define COURSE_PICK_H
#include "../../F407_Mango_Logic/pc_pick.h"
#include "../../F407_Mango_Logic/mission.h"
/* Optional foreground consumer. The CAN1-only build acknowledges receipt only.
 * Binding a controller never executes an old target. */
/* Attach the stationary mission after its real calibration / feedback task is installed. */
bool course_bind_pick_mission(Mission *mission);
/* uart may be a UART_HandleTypeDef*. write queues a complete reply on that port. */
void course_bind_pick_uart(void *uart,PcPickWrite write);
bool course_pick_line(const char *line,uint32_t now);
/* Copy the last receipt for physical extension ID3/4 for diagnostics. No dispatch. */
bool course_last_pick(unsigned extend_id,VisionPacket *target,uint8_t *result);
#endif
