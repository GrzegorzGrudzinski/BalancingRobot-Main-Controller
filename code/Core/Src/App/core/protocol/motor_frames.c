/*
    motor_frames.c
*/
#include "motor_frames.h"

uint8_t calculate_checksum(void* data, size_t length) {
    if(length==0 ) return 0;

    uint8_t crc = 0;
    uint8_t* byte = (uint8_t*)data;

    for (size_t i = 0; i < length-1; i++) {
        crc ^= byte[i];
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }

    return crc;
}
