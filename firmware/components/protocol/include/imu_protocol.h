#ifndef STAGE5I5_IMU_PROTOCOL_H
#define STAGE5I5_IMU_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define STAGE5I5_IMU_FRAME_SIZE 36u
#define STAGE5I5_IMU_PAYLOAD_SIZE 32u

uint32_t stage5i5_crc32(const uint8_t *data, size_t length);
void stage5i5_encode_frame(uint8_t frame[STAGE5I5_IMU_FRAME_SIZE], uint32_t sequence,
                           uint64_t timestamp_us, const int16_t accel[3],
                           const int16_t gyro[3], uint8_t status);

#endif
