/*
    robot_params.h

    Runtime parameters of the robot core: controller gains, geometry, estimation,
    supervisor limits and timings, PC link timeout.
    
    The core keeps its own copy (RobotCore_t.params) and reads only that, so the same
    code runs on the STM32 (robot_app.c) and in SiL (sil/core_api.c, mirrored in
    sil/robot_core.py: keep field order and types in sync).
*/

#ifndef ROBOT_PARAMS_H_
#define ROBOT_PARAMS_H_

#include <stdint.h>

//======================
//  Runtime parameters
//======================
typedef struct { float kp, ki, kd, max_out, max_i; } PidParams_t;

// Parameters of one controller each: only control/ (and the SiL facade) reads them.
// A new controller adds its own struct here and one field in RobotParams_t.
typedef struct {
    PidParams_t pos, vel, pitch, yaw;
    float vel_i_gate;           // [m/s] velocity integral only below this wheel speed
} CascadeParams_t;

typedef struct {
    PidParams_t pitch;          // single PID on pitch
} PidOnlyParams_t;

typedef struct {
    // controllers (controllers_config.c picks the one that is built in)
    CascadeParams_t cascade;
    PidOnlyParams_t pid;
    // geometry
    float wheel_radius;         // [m]
    float wheel_base;           // [m] wheel to wheel
    // estimation
    float imu_angle_offset;     // [deg]
    float wheel_vel_lpf_tf;     // [s] = MOT_VEL_FILTER on the ESP
    // supervisor
    float target_angle;         // [deg]
    float start_angle;          // [deg] max |pitch| to start
    float max_angle;            // [deg] |pitch| above -> FALLEN
    float max_velocity;         // [m/s] faster -> wheels in the air
    float max_pos_step;         // [m] max relative position target (SET_TARGET TARGET_POS)
    float max_yaw_step;         // [rad] max relative yaw target (SET_TARGET TARGET_YAW)
    float max_cmd_vel;          // [m/s] max |v| from CMD_VEL_LIN
    float max_cmd_yaw_rate;     // [rad/s] max |w| from CMD_VEL_ANG
    uint16_t upright_ticks;     // control cycles upright before the start
    uint16_t stop_ack_ticks;    // control cycles to wait for the STOP ack
    uint16_t sat_ticks;         // control cycles of saturated output -> ERROR
    float    sat_current;       // [A] mean motor command at or above this level counts as saturated
    uint32_t motor_fb_timeout_us;
    uint8_t  imu_err_limit;     // IMU errors in a row -> ERROR
    // PC link
    uint16_t pc_timeout_ticks;  // control cycles without a PC frame -> stop
} 
RobotParams_t;

void robotParamsDefault(RobotParams_t *p); // fills p from the #defines above



#endif /* ROBOT_PARAMS_H_ */
