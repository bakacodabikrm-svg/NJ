#ifndef WIT_IMU_H
#define WIT_IMU_H
#include <stdint.h>

#define WIT_IMU_NO_UPDATE 0u
#define WIT_IMU_YAW_UPDATED 1u
#define WIT_IMU_GYRO_UPDATED 2u
#define WIT_IMU_BYTE_GAP_MS 50u

typedef struct {
    float yaw_deg, gyro_z_dps;
    uint32_t yaw_ms, gyro_ms, yaw_seq, gyro_seq;
    uint8_t yaw_valid, gyro_valid;
} wit_imu_sample_t;

typedef struct {
    wit_imu_sample_t sample;
    uint8_t bytes[11], used;
    uint32_t last_byte_ms, frames_ok, checksum_errors, gap_resets;
    uint32_t rate_window_ms, rate_window_seq, gyro_hz;
    float filter_s1, filter_s2;
    uint8_t filter_active;
} wit_imu_t;

void wit_imu_init(wit_imu_t *imu);
/* Feed in arrival order from the UART ISR queue, retaining each byte's ISR
 * timestamp. Returns YAW_UPDATED/GYRO_UPDATED only for a verified frame.
 * Timestamp is the frame's last-byte arrival, never the foreground parse time.
 * This is HWT101 TTL/232 binary 0x55/0x52 and 0x55/0x53, not RS485 Modbus.
 * No serial configuration or calibration commands are sent by this module. */
uint8_t wit_imu_feed(wit_imu_t *imu, uint8_t byte, uint32_t received_ms);
int wit_imu_yaw_fresh(const wit_imu_t *imu, uint32_t now_ms, uint32_t max_age_ms);
int wit_imu_gyro_fresh(const wit_imu_t *imu, uint32_t now_ms, uint32_t max_age_ms);
/* [-180,180); use error(target - measured), handles +179/-179 crossing. */
float wit_imu_wrap_deg(float degrees);
#endif
