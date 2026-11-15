/*
    pc_telemetry.h
*/

#ifndef PC_TELEMETRY_H
#define PC_TELEMETRY_H

#include "main.h"
#include "control.h"
#include "imu_handler.h"
#include "dualFOC_communication.h"
#include "telemetry_pack.h" // TelemetryPacket_t, telemetryPack()

// Populates the frame with the current control cycle's state
void create_telemetry_packet(
    TelemetryPacket_t *packet,
    const Controller_t *ctrl,
    const FeedbackPacket_t *fb,
    const MotorLinkInfo_t *link,
    uint8_t robot_state,
    float out_l, float out_r
);

// Sends the frame over USB CDC (NULL = no new frame in this iteration)
void RobotLog(const TelemetryPacket_t* packet);

#endif // PC_TELEMETRY_H