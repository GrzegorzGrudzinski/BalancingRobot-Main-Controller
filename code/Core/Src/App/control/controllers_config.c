/*
    controllers.c
*/

#include "controllers_config.h"
#include "control.h"
#include "robot_config.h"
#include "robot_params.h" // CONTROLLER

#if CONTROLLER == CTRL_TYPE_PID
    #include "pid.h"
    #include "pid_wrapper.h"
#elif CONTROLLER == CTRL_TYPE_CASCADE_PID
    #include "cascade_pid.h"
#endif
    

static PID_Config_t pidConfig(const PidParams_t *p) {
    PID_Config_t c = { .Kp = p->kp, .Ki = p->ki, .Kd = p->kd, .max_output = p->max_out, .max_i = p->max_i };
    return c;
}

void controlSystemInit (Controller_t* ctrl, CtrlData_t* storage, const RobotParams_t* params) {
#if CONTROLLER == CTRL_TYPE_PID
    PID_Config_t pid_cfg = pidConfig(&params->pid.pitch);

    ctrl->ctrl_type = CTRL_TYPE_PID;

    ctrl->init = PID_InitFunct;
    ctrl->run  = PID_RunFunct;
    ctrl->reset= PID_ResetFunct;

    pidInit(storage, &pid_cfg);
    controlInit(ctrl, (void*)storage);
#elif CONTROLLER == CTRL_TYPE_CASCADE_PID
    PID_Config_t position_pid_cfg = pidConfig(&params->cascade.pos);
    PID_Config_t velocity_pid_cfg = pidConfig(&params->cascade.vel);
    storage->vel_i_gate = params->cascade.vel_i_gate;
    PID_Config_t pitch_pid_cfg    = pidConfig(&params->cascade.pitch);
    PID_Config_t yaw_pid_cfg      = pidConfig(&params->cascade.yaw);

    ctrl->ctrl_type = CTRL_TYPE_CASCADE_PID;

    ctrl->init = CASCADE_PID_InitFunct;
    ctrl->run  = CASCADE_PID_RunFunct;
    ctrl->reset= CASCADE_PID_ResetFunct;
    
    pidInit(&storage->pid_position,   &position_pid_cfg);
    pidInit(&storage->pid_velocity,   &velocity_pid_cfg);
    pidInit(&storage->pid_pitch_angle,&pitch_pid_cfg);
    pidInit(&storage->pid_yaw_angle,  &yaw_pid_cfg);
    controlInit(ctrl, (void*)storage);
#endif
}


void controlSetParam(Controller_t* ctrl, uint8_t id, float value) {
#if CONTROLLER == CTRL_TYPE_CASCADE_PID
    CASCADE_t *c = (CASCADE_t*)ctrl->config_data; // = storage, set in controlSystemInit()
    if (c == NULL || !(value >= 0.0f && value <= 100.0f)) return; // also rejects NaN and inf

    switch (id) {
      case CTRL_PARAM_POS_KP:    c->pid_position.Kp    = value; break;
      case CTRL_PARAM_VEL_KP:    c->pid_velocity.Kp    = value; break;
      case CTRL_PARAM_VEL_MAX_I: c->pid_velocity.max_i = value; break;
      case CTRL_PARAM_PITCH_KP:  c->pid_pitch_angle.Kp = value; break;
      case CTRL_PARAM_PITCH_KD:  c->pid_pitch_angle.Kd = value; break;
      case CTRL_PARAM_YAW_KP:    c->pid_yaw_angle.Kp   = value; break;
      case CTRL_PARAM_YAW_KD:    c->pid_yaw_angle.Kd   = value; break;
      case CTRL_PARAM_YAW_KI: {  // keep I continuous, as CTRL_PARAM_VEL_KI
        PID_t *pid = &c->pid_yaw_angle;
        pid->Ki = value;
        pid->error_sum = (value != 0.0f) ? pid->I / value : 0.0f;
        break;
      }
      case CTRL_PARAM_VEL_KI: {  // keep I continuous: I = Ki * error_sum (Ki = 0 drops I to 0)
        PID_t *pid = &c->pid_velocity;
        pid->Ki = value;
        pid->error_sum = (value != 0.0f) ? pid->I / value : 0.0f;
        break;
      }
      default: break;
    }
#else
    (void)ctrl; (void)id; (void)value; // no runtime gains for this controller type yet
#endif
}
