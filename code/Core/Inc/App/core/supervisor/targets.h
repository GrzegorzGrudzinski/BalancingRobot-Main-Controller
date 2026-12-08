/*
    targets.h

    Targets of the controller: safe reset and the motion commands
*/
#ifndef TARGETS_H_
#define TARGETS_H_

#include "control_types.h"
#include "robot_cmd.h"    // RobotCmd_t
#include "robot_params.h" // RobotParams_t: limits

// HALT, SET_TARGET, VEL_LIN, VEL_ANG, HEARTBEAT
void targetApplyCmd(const RobotCmd_t *cmd, TargetState_t *t_state, const ControlState_t *c_state, const RobotParams_t *p);
void targetReset(TargetState_t *t_state, const ControlState_t *c_state); // hold position, keep yaw, upright

#endif /* TARGETS_H_ */
