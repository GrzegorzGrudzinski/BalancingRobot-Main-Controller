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

// Sends the frame over USB CDC (NULL = no new frame in this iteration)
void RobotLog(const TelemetryPacket_t* packet);

#endif // PC_TELEMETRY_H