#include "wit_imu.h"
#include <string.h>
#include <math.h>

static int32_t signed_le16(const uint8_t *p)
{
    uint32_t n = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
    return n >= 32768u ? (int32_t)n - 65536 : (int32_t)n;
}

void wit_imu_init(wit_imu_t *imu)
{
    if (imu) memset(imu, 0, sizeof(*imu));
}

static int recognized(uint8_t type)
{
    return type == 0x52u || type == 0x53u;
}

static void resync(wit_imu_t *imu)
{
    unsigned i;
    for (i = 1; i < 11; ++i) {
        if (imu->bytes[i] == 0x55u &&
            (i == 10 || recognized(imu->bytes[i+1]))) {
            imu->used = (uint8_t)(11-i);
            memmove(imu->bytes, &imu->bytes[i], imu->used);
            return;
        }
    }
    imu->used = 0;
}

uint8_t wit_imu_feed(wit_imu_t *imu, uint8_t byte, uint32_t received_ms)
{
    unsigned i;
    uint8_t sum = 0, result;
    if (!imu) return WIT_IMU_NO_UPDATE;
    if (imu->used && (uint32_t)(received_ms - imu->last_byte_ms) > WIT_IMU_BYTE_GAP_MS) {
        imu->used = 0;
        ++imu->gap_resets;
    }
    imu->last_byte_ms = received_ms;
    if (!imu->used) {
        if (byte == 0x55u) imu->bytes[imu->used++] = byte;
        return WIT_IMU_NO_UPDATE;
    }
    if (imu->used == 1 && !recognized(byte)) {
        imu->used = byte == 0x55u ? 1u : 0u;
        return WIT_IMU_NO_UPDATE;
    }
    imu->bytes[imu->used++] = byte;
    if (imu->used != 11) return WIT_IMU_NO_UPDATE;
    for (i = 0; i < 10; ++i) sum = (uint8_t)(sum + imu->bytes[i]);
    if (sum != imu->bytes[10]) {
        ++imu->checksum_errors;
        resync(imu);
        return WIT_IMU_NO_UPDATE;
    }
    ++imu->frames_ok;
    if (imu->bytes[1] == 0x53u) {
        imu->sample.yaw_deg = (float)signed_le16(&imu->bytes[6]) * (180.0f / 32768.0f);
        imu->sample.yaw_ms = received_ms;
        imu->sample.yaw_valid = 1;
        ++imu->sample.yaw_seq;
        result = WIT_IMU_YAW_UPDATED;
    } else {
        /* HWT101 protocol scaling is 2000 dps, even though the sensor's
         * specified measuring range is +/-400 dps. bytes4/5 are RAW gyro Z;
         * bytes6/7 are the calibrated Z angular velocity used by control. */
        float raw=(float)signed_le16(&imu->bytes[6])*(2000.0f/32768.0f);
        uint32_t elapsed=received_ms-imu->rate_window_ms;
        if (elapsed>=500u) {
            imu->gyro_hz=(imu->sample.gyro_seq+1u-imu->rate_window_seq)*1000u/elapsed;
            imu->rate_window_ms=received_ms;
            imu->rate_window_seq=imu->sample.gyro_seq+1u;
        }
        uint8_t mode = 0;
        if (received_ms - imu->sample.gyro_ms <= 5u) {
            if (imu->gyro_hz >= 850u && imu->gyro_hz <= 1150u) mode = 1;
            else if (imu->gyro_hz >= 420u && imu->gyro_hz <= 580u) mode = 2;
        }
        if (mode) {
            /* Butterworth low pass at 30 Hz (mode 1: 1 kHz, mode 2: 500 Hz), transposed direct form II. */
            const float b0 = mode == 1 ? .00782021f : .02785977f;
            const float b1 = mode == 1 ? .01564042f : .05571953f;
            const float b2 = b0;
            const float a1 = mode == 1 ? -1.7347258f : -1.47548044f;
            const float a2 = mode == 1 ? .7660066f : .58691951f;
            if (imu->filter_active != mode) {
                imu->filter_s1 = (1.f - b0) * raw;
                imu->filter_s2 = (b2 - a2) * raw;
            }
            imu->sample.gyro_z_dps = b0 * raw + imu->filter_s1;
            imu->filter_s1 = b1 * raw - a1 * imu->sample.gyro_z_dps + imu->filter_s2;
            imu->filter_s2 = b2 * raw - a2 * imu->sample.gyro_z_dps;
            imu->filter_active = mode;
        } else {
            imu->filter_active = 0;
            imu->sample.gyro_z_dps = raw;
        }
        imu->sample.gyro_ms = received_ms;
        imu->sample.gyro_valid = 1;
        ++imu->sample.gyro_seq;
        result = WIT_IMU_GYRO_UPDATED;
    }
    imu->used = 0;
    return result;
}

int wit_imu_yaw_fresh(const wit_imu_t *imu, uint32_t now_ms, uint32_t max_age_ms)
{
    return imu && imu->sample.yaw_valid &&
           (uint32_t)(now_ms - imu->sample.yaw_ms) <= max_age_ms;
}

int wit_imu_gyro_fresh(const wit_imu_t *imu, uint32_t now_ms, uint32_t max_age_ms)
{
    return imu && imu->sample.gyro_valid &&
           (uint32_t)(now_ms - imu->sample.gyro_ms) <= max_age_ms;
}

float wit_imu_wrap_deg(float degrees)
{
    if (!isfinite(degrees)) return 0.0f;
    degrees = (float)fmod((double)degrees + 180.0, 360.0);
    if (degrees < 0.0f) degrees += 360.0f;
    return degrees - 180.0f;
}
