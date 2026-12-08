/*
    robot_cmd.c

    Translation of the sources into RobotCmd_t. A new source (a second button,
    an RC receiver, ...) gets its own robotCmdFrom...() here; the state machine stays the same.
*/
#include "robot_cmd.h"

// The button is a toggle: what a press means depends on the state. This is the whole table.
uint8_t robotCmdFromButton(RobotState_t state, RobotCmd_t *cmd) {
    cmd->src = RCMD_SRC_BUTTON;
    cmd->id = 0;
    cmd->value = 0.0f;
    switch (state) {
        case STATE_STANDBY:
            cmd->type = RCMD_START;
            cmd->id = ROBOT_MODE_NORMAL;
            return RCMD_OK;
        case STATE_CONNECT:
        case STATE_INIT:
        case STATE_BALANCING:
            cmd->type = RCMD_STOP;
            return RCMD_OK;
        case STATE_ERROR:
            cmd->type = RCMD_CLEAR_FAULT;
            return RCMD_OK;
        default:          // FALLEN, STOP: already stopping, a press means nothing
            return RCMD_ERR;
    }
}

uint8_t robotCmdFromPc(const PcCommand_t *pc, RobotCmd_t *cmd) {
    cmd->src = RCMD_SRC_PC;
    cmd->id = pc->param_id;
    cmd->value = pc->value;
    switch (pc->type) {
        case PC_CMD_START:       cmd->type = RCMD_START;       return RCMD_OK; // param_id = RobotMode_t
        case PC_CMD_STOP:        cmd->type = RCMD_STOP;        return RCMD_OK;
        case PC_CMD_CLEAR_FAULT: cmd->type = RCMD_CLEAR_FAULT; return RCMD_OK;
        case PC_CMD_HALT:        cmd->type = RCMD_HALT;        return RCMD_OK;
        case PC_CMD_SET_TARGET:  cmd->type = RCMD_SET_TARGET;  return RCMD_OK;
        case PC_CMD_VEL_LIN:     cmd->type = RCMD_VEL_LIN;     return RCMD_OK;
        case PC_CMD_VEL_ANG:     cmd->type = RCMD_VEL_ANG;     return RCMD_OK;
        case PC_CMD_HEARTBEAT:   cmd->type = RCMD_HEARTBEAT;   return RCMD_OK;
        case PC_CMD_SET_PARAM:   cmd->type = RCMD_SET_PARAM;   return RCMD_OK;
        default:                 return RCMD_ERR;                             // unknown type: ignored
    }
}
