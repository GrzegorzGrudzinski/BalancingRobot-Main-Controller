
#include "robot_params.h"
#include "robot_config.h" // for default values
/*

*/

//======================
//  Runtime parameters
//======================

void robotParamsDefault(RobotParams_t *p) {
    // Cascade PID
    p->cascade.pos = (PidParams_t){ 
        CASCADE_POS_KP, CASCADE_POS_KI, CASCADE_POS_KD, 
        CASCADE_POS_MAX_OUT, CASCADE_POS_MAX_OUT * 0.3f,
    };
    p->cascade.vel = (PidParams_t){ 
        CASCADE_VEL_KP, CASCADE_VEL_KI, CASCADE_VEL_KD, 
        CASCADE_VEL_MAX_OUT, CASCADE_VEL_MAX_I,
    }; 
    p->cascade.vel_i_gate = CASCADE_VEL_I_GATE;
    
    p->cascade.pitch = (PidParams_t){
        CASCADE_PITCH_KP,CASCADE_PITCH_KI,CASCADE_PITCH_KD,
        CASCADE_PITCH_MAX_OUT,CASCADE_PITCH_MAX_OUT * 0.3f,
    };
    p->cascade.yaw = (PidParams_t){ 
        CASCADE_YAW_KP, CASCADE_YAW_KI, CASCADE_YAW_KD, 
        CASCADE_YAW_MAX_OUT, CASCADE_YAW_MAX_OUT * 0.3f,
    };
    // Only pitch PID
    p->pid.pitch = (PidParams_t){ PID_KP, PID_KI, PID_KD, PID_MAX_OUT, PID_MAX_I };
    //
    p->wheel_base = ROBOT_WIDTH;
    p->wheel_radius = WHEEL_RADIUS;
    p->imu_angle_offset = IMU_ANGLE_OFFSET;
    p->wheel_vel_lpf_tf = WHEEL_VEL_LPF_TF;
    p->start_angle = START_ANGLE;
    p->target_angle = TARGET_ANGLE;
    p->max_angle = MAX_ANGLE;
    p->max_velocity = MAX_VELOCITY;
    p->max_pos_step = MAX_POS_STEP;
    p->max_yaw_step = MAX_YAW_STEP;
    p->max_cmd_vel = MAX_CMD_VEL;
    p->max_cmd_yaw_rate = MAX_CMD_YAW_RATE;
    p->upright_ticks = UPRIGHT_TIME;
    p->stop_ack_ticks = STOP_ACK_TIMEOUT;
    p->sat_ticks = SAT_TIMEOUT;
    p->sat_current = SAT_CURRENT;
    p->motor_fb_timeout_us = MOTOR_FB_TIMEOUT;
    p->imu_err_limit = IMU_ERR_LIMIT;
    p->pc_timeout_ticks = PC_TIMEOUT;
}
