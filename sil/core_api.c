/*
    core_api.c

    ctypes facade over robotCoreStep() (see core_api.h). Everything below the facade is firmware code.
*/
#include "core_api.h"
#include "robot_core.h"

#include <stdlib.h>
#include <string.h>

struct CoreHandle {
    RobotCore_t core;
    CoreInput_t last_in;                     /* for core_pack_telemetry() */
    PcCommand_t queue[CORE_PC_CMDS_MAX];     /* PC frames for the next step, like the USB ring buffer */
    uint8_t     queued;
    uint8_t     seq;                         /* frame counter like the PC link */
};

static void to_core_input(const CoreApiInput *a, CoreInput_t *in) {
    memset(in, 0, sizeof(*in));
    in->pitch = a->pitch;
    in->imu = (IMU_Sample_t){ a->ax, a->ay, a->az, a->gx, a->gy, a->gz };
    in->imu_ok = (uint8_t)(a->imu_ok != 0);
    in->fb.startByte  = 0xBB;
    in->fb.status     = (uint8_t)a->fb_status;
    in->fb.error      = (uint8_t)a->fb_error;
    in->fb.rx_seq     = (uint16_t)a->fb_rx_seq;
    in->fb.tx_seq     = (uint16_t)a->fb_tx_seq;
    in->fb.motor1_pos = a->left_pos;  in->fb.motor2_pos = a->right_pos;
    in->fb.motor1_vel = a->left_vel;  in->fb.motor2_vel = a->right_vel;
    in->fb.motor1_A   = a->left_A;    in->fb.motor2_A   = a->right_A;
    in->link.cmd_seq   = (uint16_t)a->cmd_seq;
    in->link.fb_age_us = (uint16_t)(a->fb_age_us > UINT16_MAX ? UINT16_MAX : a->fb_age_us);
    in->link.rtt_us    = (uint16_t)(a->rtt_us > UINT16_MAX ? UINT16_MAX : a->rtt_us);
    in->button_pressed = (uint8_t)(a->button != 0);
    in->time_ms = (uint32_t)a->time_ms;
}

int core_api_version(void) { return CORE_API_VERSION; }

void core_params_default(RobotParams_t *out) { if (out) robotParamsDefault(out); }

CoreHandle *core_create(const RobotParams_t *params) {
    CoreHandle *h = (CoreHandle *)calloc(1, sizeof(*h));
    if (h == NULL) return NULL;
    RobotParams_t p;
    if (params) p = *params; else robotParamsDefault(&p);
    robotCoreInit(&h->core, &p);
    return h;
}

void core_destroy(CoreHandle *h) { free(h); }

int core_pc_command(CoreHandle *h, int type, int param_id, float value) {
    if (h == NULL || h->queued >= CORE_PC_CMDS_MAX) return 0;
    h->queue[h->queued] = (PcCommand_t){ (uint8_t)type, ++h->seq, (uint8_t)param_id, value };
    h->queued++;
    return 1;
}

void core_step(CoreHandle *h, const CoreApiInput *in, CoreApiOutput *out) {
    if (h == NULL || in == NULL || out == NULL) return;
    to_core_input(in, &h->last_in);
    memcpy(h->last_in.pc_cmd, h->queue, sizeof(PcCommand_t) * h->queued);
    h->last_in.pc_cmd_count = h->queued;
    h->queued = 0;

    CoreOutput_t o;
    robotCoreStep(&h->core, &h->last_in, &o);

    const RobotCore_t *c = &h->core;
    out->send_motor_cmd = o.send_motor_cmd;
    out->motor_cmd = o.motor_cmd;
    out->value1 = o.value1;
    out->value2 = o.value2;
    out->state = (int32_t)c->sm.state;
    out->pitch = c->ctrl.observed_state.pitch;
    out->pitch_rate = c->ctrl.observed_state.pitch_rate;
    out->position = c->ctrl.observed_state.position;
    out->velocity = c->ctrl.observed_state.velocity;
    out->yaw = c->ctrl.observed_state.yaw;
    out->target_position = c->ctrl.target_state.target_position;
    out->out_l = c->out_l;
    out->out_r = c->out_r;
    out->pitch_setpoint = c->ctrl.debug.pitch_setpoint;
    out->i_velocity = c->ctrl.debug.i_velocity;
}

void core_pack_telemetry(const CoreHandle *h, uint8_t *buf) {
    if (h == NULL || buf == NULL) return;
    TelemetryPacket_t pkt;
    robotCorePackTelemetry(&h->core, &h->last_in, &pkt);
    memcpy(buf, &pkt, sizeof(pkt));
}

void core_replay_enter_balancing(CoreHandle *h) {
    if (h == NULL) return;
    robotCoreReset(&h->core);
    h->core.sm.state = STATE_BALANCING;
    h->core.sm.target_sync = 1;
}

void core_struct_sizes(int *input, int *output, int *params, int *telemetry) {
    if (input) *input = (int)sizeof(CoreApiInput);
    if (output) *output = (int)sizeof(CoreApiOutput);
    if (params) *params = (int)sizeof(RobotParams_t);
    if (telemetry) *telemetry = (int)sizeof(TelemetryPacket_t);
}
