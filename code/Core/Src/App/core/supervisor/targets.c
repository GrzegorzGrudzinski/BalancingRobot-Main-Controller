/*
    targets.c
*/
#include "targets.h"
#include "robot_config.h" // TARGET_ANGLE, MAX_POS_STEP

#include <math.h> // fabsf

// static int constrain(int x, int lower, int upper) {
//     if (x < lower) return lower;
//     if (x > upper) return upper;
//     return x;
// }

static void pcSetTargetState(TargetState_t *t_state, const ControlState_t *c_state, const PcCommand_t *cmd) {
    /*
      TODO: every value has to be checked with limits from Limits_t
     // t_state->target_position = constrain(target, limit, -limit); // updated at the beginning and via feedback
    */
    switch (cmd->param_id) {
        case PC_PARAM_TARGET_POS:
           if (!(fabsf(cmd->value) <= MAX_POS_STEP)) return; // also rejects NaN and inf
           t_state->target_position = c_state->position + cmd->value;
           break;
        case PC_PARAM_TARGET_YAW:
           if (!(fabsf(cmd->value) <= MAX_YAW_STEP)) return; // also rejects NaN and inf
           t_state->target_yaw = c_state->yaw + cmd->value; 
           break;
        case PC_PARAM_TARGET_PITCH:
              //    t_state->target_pitch = cmd->value; break;
        case PC_PARAM_TARGET_VEL:
        //    t_state->target_velocity = cmd->value; break;
        default:
            break;
    }

}

void pcProcessCMD (const PcCommand_t *cmd, TargetState_t *t_state, const ControlState_t *c_state) {

    switch (cmd->type) {
        case PC_CMD_SET_TARGET: pcSetTargetState(t_state, c_state, cmd);   break;
        case PC_CMD_STOP:       targetReset(t_state, c_state);             break;
        case PC_CMD_HEARTBEAT:  break; // refreshes the timeout (robot_core.c)
        // case PC_CMD_SET_PARAM:  pcSetCtrlParam(cmd->param_id, cmd->value); break;
        default: break; // SET_PARAM handled in robot_core.c
    }
}

void targetReset(TargetState_t *t_state, const ControlState_t *c_state) {
    // hold current position as target so robot does not go to random point after reset
    t_state->target_position = c_state->position;
    t_state->target_velocity = 0.0f;
    t_state->target_pitch    = TARGET_ANGLE;
    t_state->target_yaw      = c_state->yaw; //0.0f;
}
