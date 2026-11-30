/*
    robot_sm.c

    Robots state machine
*/
#include "robot_core.h"
#include "robot_config.h" // ONE_SEC, CONTROL_DT

#include <math.h>

static void smSend(CoreOutput_t *out, uint8_t cmd, float v1, float v2) {
    out->send_motor_cmd = 1;
    out->motor_cmd = cmd;
    out->value1 = v1;
    out->value2 = v2;
}

// Every state change goes through here: the timers and flags of a state start at zero each time it is entered 
static void smEnter(RobotSm_t *sm, RobotState_t next) {
    if (next == sm->state) return;
    sm->state = next;
    sm->init_timer = 0;
    sm->idle_timer = 0;
    sm->upright_timer = 0;
    sm->stop_timer = 0;
    sm->err_timer = 0;
    sm->clear_requested = 0;
    sm->sat_timer = 0;
    sm->sat_dir = 0;
}



// Requests (start / stop / clear_fault) come in req from robot_core.c
void robotSmStep(RobotCore_t *c, const CoreInput_t *in, const SmRequests_t *req, CoreOutput_t *out) {
    RobotSm_t *sm = &c->sm;
    const RobotParams_t *p = &c->params;
    ControlState_t *st = &c->ctrl.observed_state;

    // check errors during startup
    if ((sm->state == STATE_STANDBY || sm->state == STATE_CONNECT || sm->state == STATE_INIT) &&
        (in->fb.status == CMD_ERROR || in->fb.error != ERR_OK)) {
      smEnter(sm, STATE_ERROR);
    }
    switch (sm->state) {
      case STATE_STANDBY:{
          if (req->start && !req->stop) {  // a STOP in the same cycle wins
            sm->mode = req->mode;
            robotCoreReset(c);
            c->out_l = 0.0f; c->out_r = 0.0f;

            smSend(out, CMD_START_INIT, 0, 0);
          }
          if (in->fb.status == CMD_START_INIT) {
            smEnter(sm, STATE_CONNECT);
          }
        break;
      }

      case STATE_CONNECT:{ // check if the communication is ok - wait for the message from motor controller
        if (req->stop) {  // cancel the start: the ESP acks STOP in its CONNECT/INIT
          smSend(out, CMD_STOP, 0, 0);
          smEnter(sm, STATE_STOP);   // waits for the CMD_STOP ack, then STANDBY
          break;
        }
        if (in->fb.status == CMD_HELLO_MOTOR) {
          if (++sm->init_timer >= ONE_SEC/10) { // (100 ms)
            smSend(out, CMD_HELLO_MASTER, 0.0, 0.0);
            sm->hello_tx_seq = in->fb.tx_seq; // newer frames = motor driver still in CONNECT
            smEnter(sm, STATE_INIT);
          }
        }
        break;
      }

      case STATE_INIT:{ //  wait until everything is ready
        if (req->stop) {  // cancel the start
          smSend(out, CMD_STOP, 0, 0);
          smEnter(sm, STATE_STOP);   // waits for the CMD_STOP ack, then STANDBY
          break;
        }

        if (in->fb.status == CMD_HELLO_MOTOR && in->fb.tx_seq != sm->hello_tx_seq) {
          smEnter(sm, STATE_CONNECT);
          break;
        }

        // Robot has to be vertical to continue
        if (fabsf(st->pitch) < p->start_angle && sm->imu_err_streak == 0) {
          if (sm->upright_timer < p->upright_ticks) sm->upright_timer++;
        } else {
          sm->upright_timer = 0;
        }

        if (sm->upright_timer >= p->upright_ticks && ++sm->idle_timer >= ONE_SEC/50) { // every 20 ms
          smSend(out, CMD_INIT, 0.0f, 0.0f);
          sm->idle_timer = 0;
        }
        if (in->fb.status == CMD_START) {
          robotCoreReset(c); // update the controller; also: every BALANCING run starts without PC control
          sm->target_sync = 1; // wait for real motor position data
          smEnter(sm, STATE_BALANCING);
        }
        break;
      }

      case STATE_BALANCING:{ // normal operation
        if (fabsf(st->pitch) > p->max_angle ){ // Out of range
          smSend(out, CMD_STOP, 0, 0);
          smEnter(sm, STATE_FALLEN);
          break;
        }
        if (req->stop){ // manual stop
          smSend(out, CMD_STOP, 0, 0);
          smEnter(sm, STATE_STOP);
          break;
        }
        if (sm->imu_err_streak >= p->imu_err_limit) { // imu error
          smSend(out, CMD_STOP, 0, 0);
          smEnter(sm, STATE_ERROR);
          break;
        }
        if (in->link.fb_age_us > p->motor_fb_timeout_us) {  // Motor feedback timeout
          smSend(out, CMD_STOP, 0, 0);
          smEnter(sm, STATE_ERROR);
          break;
        }
        // robot in the air: wheels too fast or pitch output saturated in one direction for too long
        float out_curr = 0.5f * (c->out_l + c->out_r); // mean motor command of the prev cycle [A], any controller
        int8_t dir = (out_curr >= p->sat_current) ? 1 : (out_curr <= -p->sat_current) ? -1 : 0;
        if (dir != 0 && dir == sm->sat_dir) {
          if (sm->sat_timer < UINT16_MAX) sm->sat_timer++;
        } else {
          sm->sat_timer = 0;
        }
        sm->sat_dir = dir;

        if (fabsf(st->velocity) > p->max_velocity || sm->sat_timer >= p->sat_ticks) {
          smSend(out, CMD_STOP, 0, 0);
          smEnter(sm, STATE_ERROR);
          break;
        }

        // wait for the first frame with real wheel positions
        if (sm->target_sync && in->fb.status == CMD_SET_VAL) {
          robotCoreReset(c); // ? or target ?
          sm->target_sync = 0;
        }

        // 2. Calculate
        controlRun(&c->ctrl, CONTROL_DT, &c->out_l, &c->out_r);

        // 3. Check motor status and send data to ESCs
        if (in->fb.status == CMD_ERROR || in->fb.error != ERR_OK) {
          smEnter(sm, STATE_ERROR);
        }
        else if (in->fb.status == CMD_STOP) {
          smEnter(sm, STATE_STANDBY);
        }
        else {
          smSend(out, CMD_SET_VAL, c->out_l, c->out_r);
        }
        break;
      }

      case STATE_FALLEN:
      case STATE_STOP:{
        c->out_l = 0.0f; c->out_r = 0.0f;
        smSend(out, CMD_STOP, 0, 0); // every cycle, until motor driver acks

        if (in->fb.status == CMD_STOP) {
          sm->stop_timer = 0;
          robotCoreReset(c);
          smEnter(sm, STATE_STANDBY);
        }
        else if (++sm->stop_timer >= p->stop_ack_ticks) {  // mot driver doesnt respond
          smEnter(sm, STATE_ERROR);
        }
        break;
      }

      case STATE_ERROR:{
        c->out_l = 0.0f; c->out_r = 0.0f;

        if (req->clear_fault) {
          sm->clear_requested = 1;
          robotCoreReset(c);
        }
        if (++sm->err_timer >= ONE_SEC/10) { // every 100 ms
          sm->err_timer = 0;
          smSend(out, sm->clear_requested ? CMD_CLR_FLT : CMD_STOP, 0.0f, 0.0f);
        }
        if (sm->clear_requested && in->fb.status == CMD_CLR_FLT) {
          sm->clear_requested = 0;
          smEnter(sm, STATE_STANDBY);
        }
        break;
      }

      default:{
        smSend(out, CMD_STOP, 0, 0);
        robotCoreReset(c);
        c->out_l = 0.0f; c->out_r = 0.0f;
        break;
      }
    }
}
