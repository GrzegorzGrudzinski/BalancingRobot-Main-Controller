/*
    cascade_pid.c
*/

#include "cascade_pid.h"
#include "pid.h"

#include "math.h"

void CASCADE_PID_InitFunct  (Controller_t *ctrl, void* config_data) {
    (void)ctrl; (void)config_data;
}


void CASCADE_PID_RunFunct (Controller_t *ctrl, float dt, float* out_l, float* out_r) {
    CASCADE_t* cascade = (CASCADE_t*)ctrl->config_data;

    if (cascade == NULL) {
        *out_l = 0.0f;
        *out_r = 0.0f;
        return;
    }

    // Position loop
    float target_velocity = run_pid_rate(
        &cascade->pid_position, 
        ctrl->observed_state.position, 
        ctrl->observed_state.velocity, 
        ctrl->target_state.target_position,
        dt
    );

    float velocity_final_target = target_velocity; // todo rc control // ctrl->target_state.target_velocity
    
    // Freeze vel integral when pushed (vel tresh || max pid angle output)(for quicker position recovery)
    cascade->pid_velocity.freeze_i =
        (cascade->vel_i_gate > 0.0f && fabsf(ctrl->observed_state.velocity) > cascade->vel_i_gate) ||
        (fabsf(cascade->pid_pitch_angle.output) >= cascade->pid_pitch_angle.max_output);

    // Freeze yaw integral while the yaw output is saturated (no wind-up during a turn)
    cascade->pid_yaw_angle.freeze_i =
        (fabsf(cascade->pid_yaw_angle.output) >= cascade->pid_yaw_angle.max_output);

    // Velocity loop 
    float velocity_output = run_pid_rate(
        &cascade->pid_velocity , 
        ctrl->observed_state.velocity, 
        0.0f, 
        velocity_final_target,
        dt
    );
    float target_pitch = -velocity_output;
    float pitch_final_target = ctrl->target_state.target_pitch + target_pitch;
    
    // Pitch loop
    float output = run_pid_rate(
        &cascade->pid_pitch_angle, 
        ctrl->observed_state.pitch, 
        ctrl->observed_state.pitch_rate, 
        pitch_final_target,
        dt
    );

    // Yaw loop
    float yaw_offset = run_pid_rate(
        &cascade->pid_yaw_angle, 
        ctrl->observed_state.yaw, 
        ctrl->observed_state.yaw_rate, 
        ctrl->target_state.target_yaw,
        dt
    );
    
    // Output
    *out_l = output - yaw_offset;
    *out_r = output + yaw_offset;


    //  
    ctrl->debug.position_output = target_velocity;
    ctrl->debug.velocity_output = velocity_output;
    ctrl->debug.pitch_setpoint  = pitch_final_target;
    ctrl->debug.pitch_output    = output;
    ctrl->debug.yaw_output      = yaw_offset;
    ctrl->debug.i_position      = cascade->pid_position.I;
    ctrl->debug.i_velocity      = cascade->pid_velocity.I;
    ctrl->debug.i_pitch         = cascade->pid_pitch_angle.I;
    
    ctrl->control_data = cascade;
}


void CASCADE_PID_ResetFunct (Controller_t *ctrl) {
    CASCADE_t* cascade = (CASCADE_t*)ctrl->config_data;
    
    if (cascade != NULL) {
        pid_reset(&cascade->pid_position,    ctrl->observed_state.position);
        pid_reset(&cascade->pid_velocity,    ctrl->observed_state.velocity);
        pid_reset(&cascade->pid_pitch_angle, ctrl->observed_state.pitch);
        pid_reset(&cascade->pid_yaw_angle,   ctrl->observed_state.yaw);
    }
}
 