
#include "wheel_odometry.h"
#include "robot_config.h" // DEG_TO_RAD

#define PITCH_COUPLING_SIGN (-1.0f) // pitch > 0 leans towards -x, so the encoder sees +r*pitch_rate 

void wheelOdometryInit(WheelOdometry_t *o) {
    o->pitch_rate_lpf = 0.0f;
}

void wheelOdometryUpdate(WheelOdometry_t *o, const RobotParams_t *p, const WheelMeas_t *w,
                         float dt, ControlState_t *state) {
    state->left_wheel_pos  = w->left_pos;
    state->right_wheel_pos = w->right_pos;

    // Low-pass the pitch rate like the ESP wheel speed (MOT_VEL_FILTER) before subtracting it
    const float a = p->wheel_vel_lpf_tf / (p->wheel_vel_lpf_tf + dt);
    o->pitch_rate_lpf = a * o->pitch_rate_lpf + (1.0f - a) * state->pitch_rate;
    
    // Velocity, with correction to angle change
    state->velocity = ((w->left_vel + w->right_vel)*0.5f + PITCH_COUPLING_SIGN*(o->pitch_rate_lpf*DEG_TO_RAD)) * p->wheel_radius;
    state->position = (state->left_wheel_pos + state->right_wheel_pos)*p->wheel_radius*0.5f;
    state->yaw = (state->right_wheel_pos - state->left_wheel_pos) * p->wheel_radius / (p->wheel_base); // rad
}
