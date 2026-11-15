/*
    motor_frames.c
*/
#include "motor_frames.h"

uint8_t calculate_checksum(void* data, size_t length) {
    if(length==0 ) return 0;

    uint8_t checksum = 0;
    uint8_t* byte = (uint8_t*)data;

    for (size_t i = 0; i < length-1; i++) {
        checksum ^= byte[i];
    }

    return checksum;
}
