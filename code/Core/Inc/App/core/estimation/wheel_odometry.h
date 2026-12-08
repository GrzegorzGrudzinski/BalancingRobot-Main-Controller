/*
    wheel_odometry.h

    Position, velocity and heading of the robot from the wheel encoders.
*/
#ifndef WHEEL_ODOMETRY_H_
#define WHEEL_ODOMETRY_H_

#include "control_types.h"
#include "robot_params.h"

// Wheels as the ESP reports them
typedef struct {
    float left_pos, right_pos;   // [rad]
    float left_vel, right_vel;   // [rad/s], low-passed on the ESP (MOT_VEL_FILTER)
} WheelMeas_t;

typedef struct {
    float pitch_rate_lpf;        // [deg/s] pitch rate through the same low-pass as the wheel speed
} WheelOdometry_t;

void wheelOdometryInit(WheelOdometry_t *o);

// Fills position, velocity, yaw, left/right_wheel_pos of state; dt [s]
void wheelOdometryUpdate(WheelOdometry_t *o, const RobotParams_t *p, const WheelMeas_t *w,
                         float dt, ControlState_t *state);

#endif /* WHEEL_ODOMETRY_H_ */
