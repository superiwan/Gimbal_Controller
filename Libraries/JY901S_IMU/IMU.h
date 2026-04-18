#ifndef __IMU_H
#define __IMU_H

#include "stdint.h"

#ifdef __cplusplus
extern "C" {



#endif

// 全部静态内联，嘎嘎棒，性能不好我赤石

extern uint16_t IMU_rawRoll, IMU_rawPinch, IMU_rawYaw;
extern float yawAngle, rollAngle, pinchAngle;
extern uint8_t IMU_buffer[12];
extern uint8_t IMU_bufferIdx;

static inline void IMU_SaveBuffer(uint8_t *buf) {
    IMU_rawRoll = buf[2] | (buf[3] << 8u);
    IMU_rawPinch = buf[4] | (buf[5] << 8u);
    IMU_rawYaw = buf[6] | (buf[7] << 8u);
    rollAngle = IMU_rawRoll / 32768.0f * 180.0f;
    pinchAngle = IMU_rawPinch / 32768.0f * 180.0f;
    yawAngle = IMU_rawYaw / 32768.0f * 180.0f;
}

static inline uint8_t IMU_CheckSum(uint8_t *buf) {
    uint8_t i;
    uint8_t checkSum = 0x00;
    // 对前四个字节求校验和
    for (i = 0; i < 10; i++) {
        checkSum += buf[i];
    }
    return checkSum;
}

static inline void IMU_PutByte(uint8_t byte) {
    if (IMU_bufferIdx == 0) {
        if (byte == 0x55) {
            IMU_buffer[IMU_bufferIdx] = byte;
            IMU_bufferIdx += 1u;
        }
    } else if (IMU_bufferIdx == 1) {
        if (byte == 0x53) {
            IMU_buffer[IMU_bufferIdx] = byte;
            IMU_bufferIdx += 1u;
        } else {
            IMU_bufferIdx = 0u;
        }
    } else if (IMU_bufferIdx < 10) {
        IMU_buffer[IMU_bufferIdx] = byte;
        IMU_bufferIdx += 1u;
    } else if (IMU_bufferIdx == 10) {
        // 检查校验和
        if (byte == IMU_CheckSum(IMU_buffer)) {
            IMU_SaveBuffer(IMU_buffer);
        }
        IMU_bufferIdx = 0u;
    } else {
        IMU_bufferIdx = 0u;
    }
}

#ifdef __cplusplus
}
#endif


#endif
