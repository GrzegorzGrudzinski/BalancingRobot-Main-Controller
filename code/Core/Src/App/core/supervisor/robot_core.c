/*
    robot_core.c

    One control cycle
      1. observed state: pitch from the input, wheel odometry   
      2. commands: button and PC frames -> RobotCmd_t, PC timeout
      3. state machine and the controller                       
*/
#include "robot_core.h"
#include "robot_config.h" // CONTROL_DT
#include "targets.h"

#include <string.h>

void robotCoreInit(RobotCore_t *c, const RobotParams_t *p) {
    memset(c, 0, sizeof(*c));
    c->params = *p;
    wheelOdometryInit(&c->odometry);
    controlSystemInit(&c->ctrl, &c->ctrl_data, &c->params);
    targetReset(&c->ctrl.target_state, &c->ctrl.observed_state);
    c->sm.state = STATE_STANDBY;
}

void robotCoreReset(RobotCore_t *c) {
    controlReset(&c->ctrl);
    targetReset(&c->ctrl.target_state, &c->ctrl.observed_state);
    c->pc.active = 0;  // targets reset: the PC no longer drives them
}

// One command from any source
static void applyCmd(RobotCore_t *c, const RobotCmd_t *cmd, SmRequests_t *req) {
    const RobotSm_t *sm = &c->sm;
    switch (cmd->type) {
        case RCMD_START:
            if (cmd->id == ROBOT_MODE_NORMAL) { req->start = 1; req->mode = cmd->id; } // unknown mode: no start
            break;
        case RCMD_STOP:        req->stop = 1;        break;
        case RCMD_CLEAR_FAULT: req->clear_fault = 1; break;
        case RCMD_SET_PARAM:   controlSetParam(&c->ctrl, cmd->id, cmd->value); break; // gains: any state
        default:  // motion and HEARTBEAT: only while balancing on real wheel data; then the PC timeout is armed
            if (sm->state == STATE_BALANCING && !sm->target_sync) {
                if (cmd->src == RCMD_SRC_PC) c->pc.active = 1;
                targetApplyCmd(cmd, &c->ctrl.target_state, &c->ctrl.observed_state, &c->params);
            }
            break;
    }
}


void robotCoreStep(RobotCore_t *c, const CoreInput_t *in, CoreOutput_t *out) {
    ControlState_t *st = &c->ctrl.observed_state;
    RobotSm_t *sm = &c->sm;
    out->send_motor_cmd = 0;

    // 1. Observed state (on an IMU error pitch and the rates are the last good values, as before)
    st->pitch      = in->pitch;
    st->pitch_rate = in->imu.gx;
    st->yaw_rate   = -in->imu.gz * DEG_TO_RAD; // [rad/s], gyro Z is opposite to the wheel yaw
    const WheelMeas_t w = {
        .left_pos = in->fb.motor1_pos, .right_pos = in->fb.motor2_pos,
        .left_vel = in->fb.motor1_vel, .right_vel = in->fb.motor2_vel,
    };
    wheelOdometryUpdate(&c->odometry, &c->params, &w, CONTROL_DT, st); // reads st->pitch_rate set above

    if (!in->imu_ok) {
        if (sm->imu_err_streak < UINT8_MAX) sm->imu_err_streak++;
    } else {
        sm->imu_err_streak = 0;
    }

    // 2. Commands of this cycle: the button, then all PC frames received before this cycle
    SmRequests_t req = {0};
    RobotCmd_t cmd;
    if (in->button_pressed && robotCmdFromButton(sm->state, &cmd)) {
        applyCmd(c, &cmd, &req);
    }
    for (uint8_t i = 0; i < in->pc_cmd_count; i++) {
        const PcCommand_t *pc = &in->pc_cmd[i];
        c->pc.rx_age = 0;    // any valid frame keeps the link alive
        c->pc.ack_seq = pc->seq;
        if (robotCmdFromPc(pc, &cmd)) applyCmd(c, &cmd, &req);
    }

    if (c->pc.rx_age < UINT16_MAX) c->pc.rx_age++;
    if (c->pc.active && c->pc.rx_age >= c->params.pc_timeout_ticks) { // link lost: stop where the robot is, keep balancing
        targetReset(&c->ctrl.target_state, st);
        c->pc.active = 0;
    }

    // 3. State machine, controller, at most one command for the ESP
    robotSmStep(c, in, &req, out);
}

void robotCorePackTelemetry(const RobotCore_t *c, const CoreInput_t *in, TelemetryPacket_t *pkt) {
    uint8_t flags = (in->button_pressed ? TELEMETRY_FLAG_BUTTON : 0) | (in->imu_ok ? TELEMETRY_FLAG_IMU_OK : 0);
    telemetryPack(pkt, &c->ctrl, &in->fb, &in->link, (uint8_t)c->sm.state, c->out_l, c->out_r, in->time_ms, &in->imu, flags, c->pc.ack_seq);
}
