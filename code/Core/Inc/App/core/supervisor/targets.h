/*
    targets.h

    Targets of the controller: safe reset and PC SET_TARGET / STOP
*/
#ifndef TARGETS_H_
#define TARGETS_H_

#include "control_types.h"
#include "pc_command.h" // PcCommand_t

void targetReset(TargetState_t *t_state, const ControlState_t *c_state); // hold position, keep yaw, upright
void pcProcessCMD(const PcCommand_t *cmd, TargetState_t *t_state, const ControlState_t *c_state); // HEARTBEAT, STOP, SET_TARGET

#endif /* TARGETS_H_ */
