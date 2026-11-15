/**
 * pc_telemetry.c
 */

#include "pc_telemetry.h"
#include "imu_handler.h" // IMU_GetSample
#include "config.h"
#include "diag.h"

#include <stdint.h>
#include <string.h>
#include "usbd_cdc_if.h"

void create_telemetry_packet(
    TelemetryPacket_t *p,
    const Controller_t *ctrl,
    const FeedbackPacket_t *fb,
    const MotorLinkInfo_t *link,
    uint8_t robot_state,
    float out_l, float out_r)
{
    // Sensors / observed state
    IMU_Sample_t imu;
    IMU_GetSample(&imu);
    
    telemetryPack(p, ctrl, fb, link, robot_state, out_l, out_r, HAL_GetTick(), &imu); // HAL !!!

}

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