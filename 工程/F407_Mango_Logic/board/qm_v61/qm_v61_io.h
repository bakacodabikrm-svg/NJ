#ifndef QM_V61_IO_H
#define QM_V61_IO_H

#include <stdbool.h>
#include <stdint.h>
#include "../../nav.h"
#include "../../arms.h"

/* MX_GPIO_Init must run first. XSHUT outputs start asserted (low). */
void qm_v61_tof_enable(unsigned nav_direction, bool enabled);
uint8_t qm_v61_tof_address7(unsigned nav_direction);

/* Electrical samples before debouncing. The selected optocoupler output sinks
 * to MCU ground when active, and the button is shorted to ground on a press. */
typedef struct {
    bool start;
    bool mark_x[ARM_SIDES];
    bool z_lower[ARM_SIDES];
    bool z_upper[ARM_SIDES];
} QmV61Inputs;

void qm_v61_read_inputs(QmV61Inputs *inputs);
#endif

