/*
    diag_dwt.h

    DWT cycle counter
*/
#ifndef DIAG_DWT_H_
#define DIAG_DWT_H_

#include "main.h"   // CMSIS: DWT, CoreDebug, SystemCoreClock
#include <stdint.h>

void diagInit(void);
static inline uint32_t diagCycles(void) { return DWT->CYCCNT; }

// Cycle delta -> microseconds, saturated to 16 bits
static inline uint16_t diagCyclesToUs16(uint32_t cycles) {
    uint32_t us = cycles / (SystemCoreClock / 1000000U);
    return (us > UINT16_MAX) ? UINT16_MAX : (uint16_t)us;
}

#endif /* DIAG_DWT_H_ */
