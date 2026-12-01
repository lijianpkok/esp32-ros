#include "imu_protocol.h"

#include <string.h>

static void put_u16(uint8_t *output, uint16_t value)
{
    output[0] = (uint8_t)value;
    output[1] = (uint8_t)(value >> 8);
}

static void put_u32(uint8_t *output, uint32_t value)
{
    for (unsigned index = 0; index < 4; ++index) {
        output[index] = (uint8_t)(value >> (index * 8));
    }
}

static void put_u64(uint8_t *output, uint64_t value)
{
    for (unsigned index = 0; index < 8; ++index) {
        output[index] = (uint8_t)(value >> (index * 8));
    }
}

uint32_t stage5i5_crc32(const uint8_t *data, size_t length)
{
    uint32_t crc = UINT32_C(0xffffffff);
    for (size_t index = 0; index < length; ++index) {
        crc ^= data[index];
        for (unsigned bit = 0; bit < 8; ++bit) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1u);
            crc = (crc >> 1) ^ (UINT32_C(0xedb88320) & mask);
        }
    }
    return crc ^ UINT32_C(0xffffffff);
}

void stage5i5_encode_frame(uint8_t frame[STAGE5I5_IMU_FRAME_SIZE], uint32_t sequence,
                           uint64_t timestamp_us, const int16_t accel[3],
                           const int16_t gyro[3], uint8_t status)
{
    memset(frame, 0, STAGE5I5_IMU_FRAME_SIZE);
    memcpy(frame, "IMU1", 4);
    put_u32(&frame[4], sequence);
    put_u64(&frame[8], timestamp_us);
    for (unsigned axis = 0; axis < 3; ++axis) {
        put_u16(&frame[16 + axis * 2], (uint16_t)accel[axis]);
        put_u16(&frame[22 + axis * 2], (uint16_t)gyro[axis]);
    }
    frame[28] = status;
    put_u32(&frame[32], stage5i5_crc32(frame, STAGE5I5_IMU_PAYLOAD_SIZE));
}
