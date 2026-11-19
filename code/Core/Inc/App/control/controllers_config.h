/*
    controllers.h

    This module provides a unified interface for various control algorithms

*/

#ifndef CONTROLLERS_H_
#define CONTROLLERS_H_

#include "control.h"
#include "robot_params.h"
#include "robot_config.h" // CONTROLLER

// Data of the built-in controller. The caller owns it (one per robot instance), so two instances
// (firmware, SiL, tests) never share PID states. A new controller adds its branch here.
#if CONTROLLER == CTRL_TYPE_CASCADE_PID
    #include "cascade_pid.h"
    typedef CASCADE_t CtrlData_t;
#else
    #include "pid.h"
    typedef PID_t CtrlData_t;
#endif


typedef enum {
    CTRL_PARAM_POS_KP    = 1,
    CTRL_PARAM_VEL_KP    = 2,
    CTRL_PARAM_VEL_KI    = 3,
    CTRL_PARAM_VEL_MAX_I = 4,
    CTRL_PARAM_PITCH_KP  = 5,
    CTRL_PARAM_PITCH_KD  = 6,
    CTRL_PARAM_YAW_KP    = 7,
    CTRL_PARAM_YAW_KD    = 8,
    CTRL_PARAM_YAW_KI    = 9,
} CtrlParamId_t;


void controlSystemInit (Controller_t* ctrl, CtrlData_t* storage, const RobotParams_t* params); // gains from params into storage
void controlSetParam   (Controller_t* ctrl, uint8_t id, float value); // PC SET_PARAM: one gain, 0..100, unknown ids ignored

#endif /* CONTROLLERS_H_ */