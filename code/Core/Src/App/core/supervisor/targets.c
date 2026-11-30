/*
    targets.c
*/
#include "targets.h"
#include "robot_config.h" // TARGET_ANGLE

#include <math.h> // fabsf

// static int constrain(int x, int lower, int upper) {
//     if (x < lower) return lower;
//     if (x > upper) return upper;
//     return x;
// }

// SET_TARGET: relative steps, limits from RobotParams_t
static void setTarget(TargetState_t *t_state, const ControlState_t *c_state, const RobotCmd_t *cmd, const RobotParams_t *p) {
    switch (cmd->id) {
        case PC_PARAM_TARGET_POS:
           if (!(fabsf(cmd->value) <= p->max_pos_step)) return; // also rejects NaN and inf
           t_state->target_position = c_state->position + cmd->value;
           break;
        case PC_PARAM_TARGET_YAW:
           if (!(fabsf(cmd->value) <= p->max_yaw_step)) return; // also rejects NaN and inf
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

void targetApplyCmd(const RobotCmd_t *cmd, TargetState_t *t_state, const ControlState_t *c_state, const RobotParams_t *p) {
    switch (cmd->type) {
        case RCMD_SET_TARGET: setTarget(t_state, c_state, cmd, p); break;
        case RCMD_HALT:       targetReset(t_state, c_state);       break;
        case RCMD_VEL_LIN:    // fabsf(NaN) <= max is false: NaN and inf rejected
            if (fabsf(cmd->value) <= p->max_cmd_vel) t_state->target_velocity = cmd->value;
            break;
        case RCMD_VEL_ANG:
            if (fabsf(cmd->value) <= p->max_cmd_yaw_rate) t_state->target_yaw_rate = cmd->value;
            break;
        default: break;       // HEARTBEAT: refreshes the PC timeout only (robot_core.c)
    }
}


void targetReset(TargetState_t *t_state, const ControlState_t *c_state) {
    // hold current position as target so robot does not go to random point after reset
    t_state->target_position = c_state->position;
    t_state->target_velocity = 0.0f;
    t_state->target_pitch    = TARGET_ANGLE;
    t_state->target_yaw      = c_state->yaw; //0.0f;
    t_state->target_yaw_rate = 0.0f;
}
