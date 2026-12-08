#ifndef ROBOT_APP_H
#define ROBOT_APP_H

#include "main.h"
#include "pc_telemetry.h"
#include "robot_sm.h" // RobotState_t

void RobotInit(void);
TelemetryPacket_t* RobotUpdate(void);

#endif