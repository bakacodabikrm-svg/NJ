#ifndef ROWS_LASER_H
#define ROWS_LASER_H
#include "nav.h"

/* Physical TCA9548A ports, with left and right viewed facing the chassis nose. */
enum { LASER_CH_FRONT=4, LASER_CH_REAR=7, LASER_CH_LEFT=0, LASER_CH_RIGHT=3 };

void rows_laser_init(void);
void rows_laser_set_mask(uint8_t mask); /* Bits indexed by NAV_* */
uint8_t rows_laser_stopped_mask(void);  /* Sensor mode register read back as idle */
/* Instantaneous upstream levels: bit 0 SDA (PF0), bit 1 SCL (PF1). */
uint8_t rows_laser_bus_lines(void);
/* Stationary diagnostic. Each result mask uses the physical TCA channel number. */
typedef struct {
    uint8_t mux_address, selected, acknowledged, identified;
    uint16_t id[8];
    uint8_t boot[8], read_ok, reset_sent;
} LaserProbe;
LaserProbe rows_laser_probe(bool restart_unbooted);
/* Call once per millisecond. Transfers complete on the I2C2 IRQ. */
void rows_laser_poll(uint32_t now);
uint32_t rows_laser_take_peak_ms(void);
/* Index by NAV_FRONT, NAV_REAR, NAV_LEFT, NAV_RIGHT. The consumer checks age. */
void rows_laser_snapshot(NavRange ranges[NAV_SENSOR_COUNT]);
/* Sensor's original range status, or -1 when this channel has no frame. */
int rows_laser_raw_status(unsigned face);
unsigned rows_laser_recoveries(unsigned face);
void rows_laser_restart_channel(unsigned face);
/* Latest completed frame reported insufficient signal (raw 4). Distance remains unknown. */
uint8_t rows_laser_weak_mask(void);
#endif
