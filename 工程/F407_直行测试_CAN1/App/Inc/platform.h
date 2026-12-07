#ifndef STRAIGHT_PLATFORM_H
#define STRAIGHT_PLATFORM_H
#include "motor_can.h"
typedef struct {
    uint32_t bytes, last_ms, overruns, line_errors, queue_drops;
    uint32_t parse_lag_ms, tick_gap_ms, can_ms;
    uint32_t edges, last_edge_ms, polled_bytes;
    uint32_t reset_flags;
    uint32_t baud,probe;
    uint32_t dma_idle,dma_errors;
    uint8_t rx_enable; /* UE, RE, RXNEIE, NVIC, in bits 0..3 */
} GyroRxStats;
void platform_watch_gyro_rx(void);
enum { GYRO_RUN_BAUD=230400, GYRO_FACTORY_BAUD=9600, GYRO_HAVE_ANGLE=1, GYRO_HAVE_BAUD=2 };
void platform_gyro_select_baud(uint32_t baud);
unsigned platform_gyro_probe(void);
bool platform_gyro_setting(uint8_t reg,uint16_t value);
bool platform_gyro_read_rate(uint16_t *code);
void platform_gyro_measure(unsigned *angle_hz,unsigned *gyro_hz);
bool platform_progress_load(uint32_t *value);
bool platform_progress_save(uint32_t value);
bool platform_lateral_scale_load(uint32_t *value);
bool platform_jog_learning_load(uint32_t *value);
uint32_t platform_row_nonce(void);
/* UART counters are cumulative; a trace sample starts a new timing window. */
void platform_read_gyro_stats(GyroRxStats *out, bool reset_peaks);
bool platform_can_send(void *ctx, const mc_frame_t *f);
bool platform_can_send_optional(const mc_frame_t *f);
void platform_uart_write(const char *text);
void platform_uart_log_optional(const char *text);
bool platform_uart_read_byte(uint8_t *byte);
void platform_ready_led(bool on);
#endif
