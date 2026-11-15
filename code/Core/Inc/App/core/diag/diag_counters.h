/*
    diag_counters.h

    Error and event counters sent in every telemetry frame
*/
#ifndef DIAG_COUNTERS_H_
#define DIAG_COUNTERS_H_

#include <stdint.h>

typedef struct {
    volatile uint16_t loop_overrun_count;       // Tick arrived before previous one was handled
    volatile uint16_t uart_error_count;         // HAL UART errors on the ESP interface
    volatile uint16_t feedback_rx_count;        // Valid feedback frames from ESP
    volatile uint16_t feedback_crc_error_count; // Frames rejected due to checksum mismatch
    volatile uint16_t feedback_lost_count;      // Gaps in ESP tx_seq (frames dropped on the wire)
    volatile uint16_t cmd_drop_count;           // Commands not sent (UART busy)
    volatile uint16_t imu_error_count;          // Failed I2C reads from MPU6050
    volatile uint16_t telemetry_drop_count;     // Telemetry frames not sent (USB busy)
} Diag_t;

extern Diag_t diag;

void diagResetCounters(void);

#endif /* DIAG_COUNTERS_H_ */
