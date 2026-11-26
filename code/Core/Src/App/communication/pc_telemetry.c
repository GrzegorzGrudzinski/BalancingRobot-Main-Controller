/**
 * pc_telemetry.c
 */

#include "pc_telemetry.h"
#include "robot_config.h"
#include "diag_counters.h"

#include <stdint.h>
#include <string.h>
#include "usbd_cdc_if.h"

// Two buffers: CDC_Transmit_FS retains a pointer until the transfer completes,
// so an in-flight frame must not be overwritten. If USB is busy, the new frame
// is dropped (counted in diag and visible as a gap in `sequence`).
static uint8_t tx_buf[2][sizeof(TelemetryPacket_t)];
static uint8_t tx_idx = 0;

void RobotLog(const TelemetryPacket_t* packet) {
    if (packet == NULL) return;
    if ((packet->sequence % TELEMETRY_DECIMATION) != 0) return;

    memcpy(tx_buf[tx_idx], packet, sizeof(TelemetryPacket_t));
    if (CDC_Transmit_FS(tx_buf[tx_idx], sizeof(TelemetryPacket_t)) == USBD_OK) {
        tx_idx ^= 1;
    }
    else {
        diag.telemetry_drop_count++;
    }
}