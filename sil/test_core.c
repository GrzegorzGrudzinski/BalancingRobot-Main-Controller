/*
    test_core.c - unit tests of the controller core (no framework, no HAL)
    Run: make -C sil test

    Part 1 tests a single PID (pid.c), part 2 the whole cascade through the
    ctypes facade (control_api.c), i.e. exactly what the simulator calls.
*/
#include "pid.h"
#include "control_api.h"
#include "robot_params.h" 
#include "robot_core.h"
#include "robot_config.h"
#include "wheel_odometry.h"
#include "telemetry_pack.h"
#include "targets.h"  // targetApplyCmd

#include <stddef.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

static int g_fail = 0, g_checks = 0;

/* Counts every check; prints file, line and the failed condition, then a printf-style message */
#define CHECK(cond, ...) do { \
    g_checks++; \
    if (!(cond)) { g_fail++; printf("  FAIL %s:%d  %s  -> ", __FILE__, __LINE__, #cond); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

#define NEAR(a, b, tol) (fabsf((a) - (b)) <= (tol))

static PID_t make_pid(float kp, float ki, float kd, float max_out, float max_i)
{
    PID_t p;
    PID_Config_t c = { kp, ki, kd, max_out, max_i };
    pidInit(&p, &c);
    return p;
}

/* ---- PID: single step ---- */
static void test_p_only(void)
{
    PID_t p = make_pid(2.0f, 0, 0, 100, 100);
    float y = run_pid_rate(&p, 0.0f, 0.0f, 1.0f, 0.005f);
    CHECK(NEAR(y, 2.0f, 1e-6f), "y=%f", y);
}

static void test_d_on_rate_sign(void)
{
    /* D = -Kd * rate: a positive rate (measurement going up) damps the output */
    PID_t p = make_pid(0, 0, 0.04f, 100, 100);
    float y = run_pid_rate(&p, 0.0f, 50.0f, 0.0f, 0.005f);
    CHECK(NEAR(y, -2.0f, 1e-6f), "y=%f", y);
}

static void test_output_saturation(void)
{
    PID_t p = make_pid(10.0f, 0, 0, 2.0f, 1.0f);
    CHECK(NEAR(run_pid_rate(&p, 0, 0,  1, 0.005f),  2.0f, 1e-6f), "pos sat");
    CHECK(NEAR(run_pid_rate(&p, 0, 0, -1, 0.005f), -2.0f, 1e-6f), "neg sat");
}

static void test_integrator_accumulates(void)
{
    PID_t p = make_pid(0, 1.0f, 0, 100, 100);
    for (int i = 0; i < 200; i++) run_pid_rate(&p, 0, 0, 1.0f, 0.005f);   /* 1 s */
    CHECK(NEAR(p.I, 1.0f, 1e-3f), "I=%f", p.I);
}

static void test_antiwindup_recovers_immediately(void)
{
    /* back-calculation: at the limit error_sum is clamped too, so the integral leaves the limit at once */
    PID_t p = make_pid(0, 1.0f, 0, 100, 0.2f);
    for (int i = 0; i < 1000; i++) run_pid_rate(&p, 0, 0, 10.0f, 0.005f);  /* long time saturated */
    CHECK(NEAR(p.I, 0.2f, 1e-6f), "I=%f", p.I);
    CHECK(NEAR(p.error_sum, 0.2f, 1e-5f), "error_sum=%f (back-calculation)", p.error_sum);

    run_pid_rate(&p, 0, 0, -10.0f, 0.005f);                                 /* error changes sign */
    CHECK(p.I < 0.2f - 1e-3f, "I=%f - should leave the limit at once", p.I);
}

static void test_dt_nonpositive_is_noop(void)
{
    PID_t p = make_pid(2.0f, 1.0f, 0, 100, 100);
    float y1 = run_pid_rate(&p, 0, 0, 1.0f, 0.005f);
    float s1 = p.error_sum;
    float y2 = run_pid_rate(&p, 0, 0, 5.0f, 0.0f);
    float y3 = run_pid_rate(&p, 0, 0, 5.0f, -1.0f);
    CHECK(y2 == y1 && y3 == y1, "output must not change");
    CHECK(p.error_sum == s1, "state must not change");
}

static void test_reset(void)
{
    PID_t p = make_pid(1.0f, 1.0f, 0, 100, 100);
    for (int i = 0; i < 50; i++) run_pid_rate(&p, 0, 0, 1.0f, 0.005f);
    pid_reset(&p, 3.0f);
    CHECK(p.error_sum == 0 && p.I == 0 && p.output == 0 && p.lastPos == 3.0f, "reset");
}

/* ---- PID: closed loop with a simple plant x' = u - d ---- */
static void test_step_response_p(void)
{
    PID_t p = make_pid(2.0f, 0, 0, 100, 100);
    float x = 0, dt = 0.005f, xmax = 0;
    for (int i = 0; i < 500; i++) {                 /* 2.5 s = 5 time constants */
        float u = run_pid_rate(&p, x, 0, 1.0f, dt);
        x += u * dt;
        if (x > xmax) xmax = x;
    }
    CHECK(NEAR(x, 1.0f, 0.01f), "x(2.5s)=%f", x);
    CHECK(xmax <= 1.0f + 1e-4f, "no overshoot, xmax=%f", xmax);
}

static void test_integral_removes_steady_state_error(void)
{
    const float d = 0.3f, dt = 0.005f;              /* constant disturbance d */
    PID_t pp = make_pid(2.0f, 0.0f, 0, 100, 1.0f);
    PID_t pi = make_pid(2.0f, 2.0f, 0, 100, 1.0f);
    float xp = 0, xi = 0;
    for (int i = 0; i < 4000; i++) {                /* 20 s */
        xp += (run_pid_rate(&pp, xp, 0, 1.0f, dt) - d) * dt;
        xi += (run_pid_rate(&pi, xi, 0, 1.0f, dt) - d) * dt;
    }
    CHECK(NEAR(xp, 1.0f - d / 2.0f, 0.01f), "P keeps an error of d/Kp, xp=%f", xp);
    CHECK(NEAR(xi, 1.0f, 1e-3f), "PI removes the error, xi=%f", xi);
}

/* ---- Cascade through the facade ---- */
static CtrlCascadeParams cascade_params(void)   /* = config.h (keep in sync by hand until step 16.1) */
{
    CtrlCascadeParams p = {
        .position = { 0.40f, 0.0f,  0.0f,  1.0f, 0.3f * 1.0f },
        .velocity = { 6.00f, 0.50f, 0.0f,  8.0f, 0.3f * 8.0f },
        .pitch    = { 0.80f, 0.0f,  0.04f, 2.5f, 0.3f * 2.5f },
    };
    return p;
}

/* SiL defaults = firmware defaults */
static void test_params_default_from_firmware(void)
{
    CtrlCascadeParams p;
    ctrl_params_default(&p);
    CHECK(p.position.kp == CASCADE_POS_KP && p.velocity.kp == CASCADE_VEL_KP && p.velocity.ki == CASCADE_VEL_KI, "pos/vel");
    CHECK(p.pitch.kp == CASCADE_PITCH_KP && p.pitch.kd == CASCADE_PITCH_KD && p.vel_i_gate == CASCADE_VEL_I_GATE, "pitch/gate");
    CHECK(p.velocity.max_i == CASCADE_VEL_MAX_I, "velocity max_i");
}

/* ---- wheel odometry (step 16.2) ---- */
static void test_odometry_straight_and_turn(void)
{
    RobotParams_t p; robotParamsDefault(&p);
    WheelOdometry_t o; wheelOdometryInit(&o);
    ControlState_t s = {0};
    WheelMeas_t fwd = { 1.0f, 1.0f, 10.0f, 10.0f };          /* both wheels +1 rad, +10 rad/s */
    wheelOdometryUpdate(&o, &p, &fwd, 0.005f, &s);
    CHECK(NEAR(s.position, p.wheel_radius, 1e-6f) && NEAR(s.velocity, 10.0f * p.wheel_radius, 1e-5f), "straight: x=%f v=%f", s.position, s.velocity);
    CHECK(s.yaw == 0.0f, "straight: yaw=%f", s.yaw);
    WheelMeas_t turn = { -1.0f, 1.0f, 0.0f, 0.0f };          /* right forward, left back = turn left */
    wheelOdometryUpdate(&o, &p, &turn, 0.005f, &s);
    CHECK(NEAR(s.yaw, 2.0f * p.wheel_radius / p.wheel_base, 1e-6f) && s.yaw > 0.0f, "turn left: yaw=%f rad (REP-103: CCW > 0)", s.yaw);
    CHECK(NEAR(s.position, 0.0f, 1e-6f), "turn in place: x=%f", s.position);
}

static void test_odometry_removes_body_rotation(void)
{
    /* wheels still, body rotating at a steady 100 deg/s: after the low-pass the velocity is -r*rate (14.5, 14.5b) */
    RobotParams_t p; robotParamsDefault(&p);
    WheelOdometry_t o; wheelOdometryInit(&o);
    ControlState_t s = {0};
    WheelMeas_t still = { 0, 0, 0, 0 };
    s.pitch_rate = 100.0f;
    for (int i = 0; i < 400; i++) wheelOdometryUpdate(&o, &p, &still, 0.005f, &s);   /* 2 s = 40 Tf */
    CHECK(NEAR(s.velocity, -100.0f * 0.0174533f * p.wheel_radius, 1e-4f), "v=%f", s.velocity);
}

/* ---- CRC-8 (poly 0x07, init 0x00): standard check value for "123456789" is 0xF4 ---- */
static void test_crc8_check_value(void)
{
    const uint8_t msg[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    CHECK(crc8(msg, sizeof(msg)) == 0xF4, "crc8 = 0x%02X", crc8(msg, sizeof(msg)));
    uint8_t frame[sizeof(msg) + 1];                          /* last byte = checksum slot, excluded */
    memcpy(frame, msg, sizeof(msg)); frame[sizeof(msg)] = 0xAA;
    CHECK(calculate_checksum(frame, sizeof(frame)) == 0xF4, "calculate_checksum = 0x%02X",
          calculate_checksum(frame, sizeof(frame)));
}

/* ---- telemetry frame (step 16.4): layout = telemetry_frame.py, checksum ---- */
static void test_telemetry_pack_layout_and_checksum(void)
{
    CHECK(sizeof(TelemetryPacket_t) == 174, "size=%u", (unsigned)sizeof(TelemetryPacket_t));
    /* offsets in the order of _SECTIONS in telemetry_frame.py: header 10, diag 19, link 10, imu 24 ... */
    CHECK(offsetof(TelemetryPacket_t, robot_state) == 10 && offsetof(TelemetryPacket_t, cmd_seq) == 29, "diag/link");
    CHECK(offsetof(TelemetryPacket_t, imu) == 39 && offsetof(TelemetryPacket_t, observed) == 63, "imu/observed");
    CHECK(offsetof(TelemetryPacket_t, target) == 111 && offsetof(TelemetryPacket_t, debug) == 131 && offsetof(TelemetryPacket_t, out_l) == 163, "target/debug/out");
    CHECK(offsetof(TelemetryPacket_t, flags) == 171 && offsetof(TelemetryPacket_t, pc_ack_seq) == 172 && offsetof(TelemetryPacket_t, checksum) == 173, "flags/ack/checksum offset");

    Controller_t ctrl; memset(&ctrl, 0, sizeof(ctrl));
    ctrl.observed_state.pitch = 1.5f;
    FeedbackPacket_t fb; memset(&fb, 0, sizeof(fb));
    MotorLinkInfo_t link = { 7, 100, 1800 };
    IMU_Sample_t imu = { 0.1f, 0.0f, -0.98f, 2.0f, 0.0f, 0.0f };
    TelemetryPacket_t p;
    telemetryPack(&p, &ctrl, &fb, &link, 3, 0.5f, 0.5f, 12345u, &imu, TELEMETRY_FLAG_IMU_OK, 9);
    uint8_t crc = calculate_checksum(&p, sizeof(p));         /* CRC-8 of all bytes except the checksum */
    CHECK(p.checksum == crc && p.startByte == TELEMETRY_START_BYTE && p.version == TELEMETRY_VERSION,
          "checksum/header: got 0x%02X, expected 0x%02X", p.checksum, crc);
    CHECK(p.timestamp_ms == 12345u && p.imu.az == -0.98f && p.observed.pitch == 1.5f && p.cmd_seq == 7 && p.flags == 2 && p.pc_ack_seq == 9, "fields");
}

/* ---- the whole core: state machine ---- */
static CoreInput_t upright_input(void)
{
    CoreInput_t in; memset(&in, 0, sizeof(in));
    in.pitch = 0.0f;     /* robot upright (the angle comes from outside the core) */
    in.imu.az = -0.98f;  /* sensor upside down; telemetry only */
    in.imu_ok = 1;
    in.link.fb_age_us = 1000;
    return in;
}

static CoreOutput_t core_step(RobotCore_t *c, const CoreInput_t *in)
{
    CoreOutput_t out;
    robotCoreStep(c, in, &out);
    return out;
}

/* runs the handshake from STANDBY to BALANCING the way the ESP answers; returns the core in BALANCING */
static void core_to_balancing(RobotCore_t *c)
{
    RobotParams_t p; robotParamsDefault(&p);
    CoreInput_t in = upright_input();
    robotCoreInit(c, &p);
    in.button_pressed = 1;
    CoreOutput_t o = core_step(c, &in);
    CHECK(o.send_motor_cmd && o.motor_cmd == CMD_START_INIT && c->sm.state == STATE_STANDBY, "STANDBY + button -> START_INIT");
    in.button_pressed = 0;
    in.fb.status = CMD_START_INIT;
    core_step(c, &in);
    CHECK(c->sm.state == STATE_CONNECT, "START_INIT ack -> CONNECT, state=%d", c->sm.state);
    in.fb.status = CMD_HELLO_MOTOR;
    int n = 0;
    do { o = core_step(c, &in); n++; } while (c->sm.state == STATE_CONNECT && n < 100);
    CHECK(c->sm.state == STATE_INIT && o.motor_cmd == CMD_HELLO_MASTER && n == ONE_SEC / 10, "HELLO after 100 ms, n=%d", n);
    int inits = 0;
    for (int i = 0; i < 2 * UPRIGHT_TIME; i++) { o = core_step(c, &in); inits += (o.send_motor_cmd && o.motor_cmd == CMD_INIT); }
    CHECK(inits > 0 && c->sm.state == STATE_INIT, "INIT sent when upright, inits=%d", inits);
    in.fb.status = CMD_START;
    core_step(c, &in);
    CHECK(c->sm.state == STATE_BALANCING && c->sm.target_sync == 1, "START -> BALANCING");
    in.fb.status = CMD_SET_VAL;
    o = core_step(c, &in);
    CHECK(o.send_motor_cmd && o.motor_cmd == CMD_SET_VAL && o.value1 == c->out_l && c->sm.target_sync == 0, "SET_VAL every cycle");
}

static void test_core_handshake_and_fall(void)
{
    static RobotCore_t c;
    core_to_balancing(&c);
    CoreInput_t in = upright_input(); in.fb.status = CMD_SET_VAL;
    in.pitch = 50.0f;                                               /* robot fell over */
    CoreOutput_t o = core_step(&c, &in);
    CHECK(c.sm.state == STATE_FALLEN && o.motor_cmd == CMD_STOP, "|pitch| > MAX_ANGLE -> FALLEN + STOP");
    in.fb.status = CMD_STOP;
    core_step(&c, &in);
    CHECK(c.sm.state == STATE_STANDBY, "STOP ack -> STANDBY, state=%d", c.sm.state);
}

static void test_core_errors(void)
{
    static RobotCore_t c;
    core_to_balancing(&c);
    CoreInput_t in = upright_input(); in.fb.status = CMD_SET_VAL; in.imu_ok = 0;
    for (int i = 0; i < IMU_ERR_LIMIT - 1; i++) core_step(&c, &in);
    CHECK(c.sm.state == STATE_BALANCING, "%d IMU errors: still balancing", IMU_ERR_LIMIT - 1);
    CoreOutput_t o = core_step(&c, &in);
    CHECK(c.sm.state == STATE_ERROR && o.motor_cmd == CMD_STOP, "IMU_ERR_LIMIT errors -> ERROR + STOP");

    core_to_balancing(&c);
    in = upright_input(); in.fb.status = CMD_SET_VAL; in.link.fb_age_us = MOTOR_FB_TIMEOUT + 1;
    core_step(&c, &in);
    CHECK(c.sm.state == STATE_ERROR, "feedback older than MOTOR_FB_TIMEOUT -> ERROR");

    core_to_balancing(&c);
    in = upright_input(); in.fb.status = CMD_SET_VAL; in.button_pressed = 1;
    core_step(&c, &in);
    CHECK(c.sm.state == STATE_STOP, "button in BALANCING -> STOP");
    in.button_pressed = 0;                                          /* ESP never acks the STOP */
    for (int i = 0; i < STOP_ACK_TIMEOUT; i++) core_step(&c, &in);
    CHECK(c.sm.state == STATE_ERROR, "no STOP ack in STOP_ACK_TIMEOUT -> ERROR, state=%d", c.sm.state);
}

static void test_core_saturation(void)
{
    /* robot held tilted: the output sits on the limit in one direction -> ERROR after SAT_TIMEOUT */
    static RobotCore_t c;
    core_to_balancing(&c);
    CoreInput_t in = upright_input(); in.fb.status = CMD_SET_VAL; in.pitch = 20.0f;
    int n = 0;
    while (c.sm.state == STATE_BALANCING && n < 2 * SAT_TIMEOUT) { core_step(&c, &in); n++; }
    /* cycle 1 computes the saturated output, the timer counts from cycle 3 (needs the same direction twice) */
    CHECK(c.sm.state == STATE_ERROR && n == SAT_TIMEOUT + 2, "saturated for SAT_TIMEOUT -> ERROR, n=%d", n);
}

static void test_core_pc_timeout(void)
{
    static RobotCore_t c;
    core_to_balancing(&c);
    CoreInput_t in = upright_input(); in.fb.status = CMD_SET_VAL;
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_SET_TARGET, 1, PC_PARAM_TARGET_POS, 0.3f };
    in.pc_cmd_count = 1;
    core_step(&c, &in);
    float pos = c.ctrl.observed_state.position;
    CHECK(NEAR(c.ctrl.target_state.target_position, pos + 0.3f, 1e-6f) && c.pc.active, "SET_TARGET +0.3 m");
    in.pc_cmd_count = 0;
    /* pc.rx_age counts the command cycle too (as robot_app.c did): the stop comes PC_TIMEOUT - 1 cycles later */
    for (int i = 0; i < PC_TIMEOUT - 2; i++) core_step(&c, &in);
    CHECK(c.pc.active, "no timeout before PC_TIMEOUT");
    core_step(&c, &in);
    CHECK(!c.pc.active && NEAR(c.ctrl.target_state.target_position, c.ctrl.observed_state.position, 1e-6f), "PC_TIMEOUT -> target = position");
}

/* a state entered again starts with its timers at zero */
static void test_core_timers_reset_on_state_entry(void)
{
    static RobotCore_t c;
    RobotParams_t p; robotParamsDefault(&p);
    CoreInput_t in = upright_input();
    robotCoreInit(&c, &p);
    in.button_pressed = 1; core_step(&c, &in); in.button_pressed = 0;
    in.fb.status = CMD_START_INIT; core_step(&c, &in);
    in.fb.status = CMD_HELLO_MOTOR;
    for (int i = 0; i < 10; i++) core_step(&c, &in);              /* half of the 100 ms in CONNECT */
    in.fb.status = CMD_ERROR; core_step(&c, &in);                  /* ESP error during the start */
    CHECK(c.sm.state == STATE_ERROR, "error in CONNECT -> ERROR");
    in.button_pressed = 1; core_step(&c, &in); in.button_pressed = 0;
    in.fb.status = CMD_CLR_FLT; core_step(&c, &in);
    CHECK(c.sm.state == STATE_STANDBY, "CLR_FLT ack -> STANDBY, state=%d", c.sm.state);
    in.fb.status = 0x00;                                           /* no status from the ESP */
    in.button_pressed = 1; core_step(&c, &in); in.button_pressed = 0;
    in.fb.status = CMD_START_INIT; core_step(&c, &in);
    in.fb.status = CMD_HELLO_MOTOR;
    int n = 0;
    do { core_step(&c, &in); n++; } while (c.sm.state == STATE_CONNECT && n < 100);
    CHECK(n == ONE_SEC / 10, "second start waits the full 100 ms again, n=%d", n);
}

/* yaw gains over SET_PARAM touch only the yaw PID; TARGET_YAW is relative and limited */
static void test_yaw_params_and_target(void)
{
    static RobotCore_t c;
    RobotParams_t p; robotParamsDefault(&p);
    robotCoreInit(&c, &p);
    CASCADE_t *k = &c.ctrl_data;
    const float pkp = k->pid_pitch_angle.Kp, pkd = k->pid_pitch_angle.Kd;
    controlSetParam(&c.ctrl, CTRL_PARAM_YAW_KP, 2.0f);
    controlSetParam(&c.ctrl, CTRL_PARAM_YAW_KD, 0.1f);
    controlSetParam(&c.ctrl, CTRL_PARAM_YAW_KI, 2.0f);
    CHECK(k->pid_yaw_angle.Kp == 2.0f && k->pid_yaw_angle.Kd == 0.1f && k->pid_yaw_angle.Ki == 2.0f, "yaw gains set");
    CHECK(k->pid_pitch_angle.Kp == pkp && k->pid_pitch_angle.Kd == pkd, "yaw ids leave the pitch gains alone");

    TargetState_t t; memset(&t, 0, sizeof(t));
    ControlState_t s; memset(&s, 0, sizeof(s)); s.yaw = 1.0f;
    RobotCmd_t cmd = { .src = RCMD_SRC_PC, .type = RCMD_SET_TARGET, .id = PC_PARAM_TARGET_YAW, .value = 0.3f };
    targetApplyCmd(&cmd, &t, &s, &p);
    CHECK(NEAR(t.target_yaw, 1.3f, 1e-6f), "TARGET_YAW = yaw + step, target_yaw=%f", t.target_yaw);
    cmd.value = 0.6f; targetApplyCmd(&cmd, &t, &s, &p);
    CHECK(NEAR(t.target_yaw, 1.3f, 1e-6f), "TARGET_YAW above max_yaw_step ignored");
    cmd.id = PC_PARAM_TARGET_PITCH; cmd.value = 0.2f; targetApplyCmd(&cmd, &t, &s, &p);
    CHECK(NEAR(t.target_yaw, 1.3f, 1e-6f) && t.target_pitch == 0.0f, "TARGET_PITCH changes neither yaw nor pitch");
}

/* ---- full E3 (step 16.10): commands from any source (robot_cmd.c) ---- */
static void test_robot_cmd_table(void)
{
    RobotCmd_t k;
    CHECK(robotCmdFromButton(STATE_STANDBY, &k) && k.type == RCMD_START && k.id == ROBOT_MODE_NORMAL && k.src == RCMD_SRC_BUTTON, "button in STANDBY -> START");
    CHECK(robotCmdFromButton(STATE_CONNECT, &k) && k.type == RCMD_STOP, "button in CONNECT -> STOP");
    CHECK(robotCmdFromButton(STATE_INIT, &k) && k.type == RCMD_STOP, "button in INIT -> STOP");
    CHECK(robotCmdFromButton(STATE_BALANCING, &k) && k.type == RCMD_STOP, "button in BALANCING -> STOP");
    CHECK(robotCmdFromButton(STATE_ERROR, &k) && k.type == RCMD_CLEAR_FAULT, "button in ERROR -> CLEAR_FAULT");
    CHECK(!robotCmdFromButton(STATE_FALLEN, &k) && !robotCmdFromButton(STATE_STOP, &k), "button in FALLEN / STOP -> nothing");
    PcCommand_t pc = { PC_CMD_HALT, 1, 0, 0.0f };
    CHECK(PC_CMD_HALT == 0x02 && robotCmdFromPc(&pc, &k) && k.type == RCMD_HALT && k.src == RCMD_SRC_PC, "PC 0x02 -> HALT (keeps balancing, as STOP before 16.10)");
    pc.type = 0x7F;
    CHECK(!robotCmdFromPc(&pc, &k), "unknown PC type -> ignored");
}

static void test_core_full_e3(void)
{
    static RobotCore_t c;
    RobotParams_t p; robotParamsDefault(&p);
    CoreInput_t in = upright_input();
    robotCoreInit(&c, &p);

    /* START: only with a supported mode, same path as the button */
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_START, 4, 1, 0.0f }; in.pc_cmd_count = 1;   /* mode 1: not supported */
    CoreOutput_t o = core_step(&c, &in);
    CHECK(!o.send_motor_cmd && c.sm.state == STATE_STANDBY && c.pc.ack_seq == 4, "PC START with an unknown mode -> no start, ack");
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_START, 30, ROBOT_MODE_NORMAL, 0.0f };
    in.pc_cmd[1] = (PcCommand_t){ PC_CMD_STOP, 31, 0, 0.0f }; in.pc_cmd_count = 2;
    in.button_pressed = 1;                                         /* button = START in STANDBY, too */
    o = core_step(&c, &in);
    in.button_pressed = 0; in.pc_cmd_count = 1;
    CHECK(!o.send_motor_cmd && c.sm.state == STATE_STANDBY, "START + STOP in one cycle -> STOP wins, no start");
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_START, 5, ROBOT_MODE_NORMAL, 0.0f };
    o = core_step(&c, &in);
    CHECK(o.send_motor_cmd && o.motor_cmd == CMD_START_INIT && c.sm.mode == ROBOT_MODE_NORMAL, "PC START in STANDBY -> START_INIT");

    /* CONNECT: STOP cancels the start (before 16.10 nothing but the ESP could end CONNECT) */
    in.pc_cmd_count = 0; in.fb.status = CMD_START_INIT; core_step(&c, &in);
    CHECK(c.sm.state == STATE_CONNECT, "START_INIT ack -> CONNECT");
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_STOP, 6, 0, 0.0f }; in.pc_cmd_count = 1;
    o = core_step(&c, &in);
    CHECK(c.sm.state == STATE_STOP && o.motor_cmd == CMD_STOP, "PC STOP in CONNECT -> STOP");
    in.pc_cmd_count = 0; in.fb.status = CMD_STOP; core_step(&c, &in);
    CHECK(c.sm.state == STATE_STANDBY, "STOP ack -> STANDBY");
    in.fb.status = 0x00;                                           /* no status from the ESP */
    in.button_pressed = 1; core_step(&c, &in); in.button_pressed = 0;
    in.fb.status = CMD_START_INIT; core_step(&c, &in);
    in.button_pressed = 1; o = core_step(&c, &in); in.button_pressed = 0;
    CHECK(c.sm.state == STATE_STOP && o.motor_cmd == CMD_STOP, "button in CONNECT -> STOP (new in 16.10)");

    /* ERROR: CLEAR_FAULT from the PC (before 16.10 only the button), STOP does not clear */
    in.fb.status = CMD_STOP; core_step(&c, &in);                   /* STOP ack -> STANDBY */
    in.fb.status = 0x00;
    in.button_pressed = 1; core_step(&c, &in); in.button_pressed = 0;
    in.fb.status = CMD_START_INIT; core_step(&c, &in);             /* -> CONNECT */
    in.fb.status = CMD_ERROR; core_step(&c, &in);                  /* ESP error during the start */
    CHECK(c.sm.state == STATE_ERROR, "ESP error in CONNECT -> ERROR, state=%d", c.sm.state);
    in.fb.status = 0x00;
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_STOP, 7, 0, 0.0f }; in.pc_cmd_count = 1;
    core_step(&c, &in);
    CHECK(c.sm.state == STATE_ERROR && !c.sm.clear_requested, "PC STOP in ERROR -> nothing");
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_CLEAR_FAULT, 8, 0, 0.0f };
    core_step(&c, &in);
    in.pc_cmd_count = 0;
    int clr = 0;
    for (int i = 0; i < ONE_SEC / 10; i++) { o = core_step(&c, &in); clr += (o.send_motor_cmd && o.motor_cmd == CMD_CLR_FLT); }
    CHECK(c.sm.clear_requested && clr == 1, "PC CLEAR_FAULT in ERROR -> CLR_FLT every 100 ms, clr=%d", clr);
    in.fb.status = CMD_CLR_FLT; core_step(&c, &in);
    CHECK(c.sm.state == STATE_STANDBY, "CLR_FLT ack -> STANDBY");

    /* the button is read in the state of the cycle start: an ESP error in the same cycle does not clear it */
    in.fb.status = CMD_ERROR; in.button_pressed = 1; core_step(&c, &in); in.button_pressed = 0;
    CHECK(c.sm.state == STATE_ERROR && !c.sm.clear_requested, "button in STANDBY + ESP error -> ERROR, no clear (16.10)");

    /* BALANCING: motion with limits, HALT, ack, timeout; START ignored; STOP from the PC or the button */
    core_to_balancing(&c);
    in = upright_input(); in.fb.status = CMD_SET_VAL;
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_VEL_LIN, 9, 0, 0.3f };
    in.pc_cmd[1] = (PcCommand_t){ PC_CMD_VEL_ANG, 10, 0, 2.0f };       /* above MAX_CMD_YAW_RATE: rejected */
    in.pc_cmd[2] = (PcCommand_t){ PC_CMD_START, 11, ROBOT_MODE_NORMAL, 0.0f };
    in.pc_cmd_count = 3;
    core_step(&c, &in);
    CHECK(c.ctrl.target_state.target_velocity == 0.3f && c.ctrl.target_state.target_yaw_rate == 0.0f && c.pc.ack_seq == 11, "CMD_VEL limits, ack");
    CHECK(c.sm.state == STATE_BALANCING && c.pc.active, "PC START in BALANCING -> ignored, PC in control");
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_VEL_LIN, 12, 0, NAN };
    in.pc_cmd[1] = (PcCommand_t){ PC_CMD_VEL_ANG, 13, 0, -1.0f };
    in.pc_cmd_count = 2;
    core_step(&c, &in);
    CHECK(c.ctrl.target_state.target_velocity == 0.3f && c.ctrl.target_state.target_yaw_rate == -1.0f, "VEL_LIN NaN rejected, VEL_ANG -1 accepted");
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_HALT, 14, 0, 0.0f }; in.pc_cmd_count = 1;
    core_step(&c, &in);
    CHECK(c.sm.state == STATE_BALANCING && c.ctrl.target_state.target_velocity == 0.0f && c.ctrl.target_state.target_yaw_rate == 0.0f, "PC HALT -> v = w = 0, keeps balancing");
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_VEL_LIN, 15, 0, 0.2f };
    core_step(&c, &in);
    in.pc_cmd_count = 0;
    for (int i = 0; i < PC_TIMEOUT; i++) core_step(&c, &in);
    CHECK(c.ctrl.target_state.target_velocity == 0.0f && !c.pc.active, "PC timeout -> v = 0 (independent of the PC)");
    in.pc_cmd[0] = (PcCommand_t){ 0x7F, 16, 0, 0.0f }; in.pc_cmd_count = 1;
    core_step(&c, &in);
    CHECK(!c.pc.active && c.pc.ack_seq == 16, "unknown PC type in BALANCING -> ack, timeout not armed (16.10)");
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_STOP, 17, 0, 0.0f };
    o = core_step(&c, &in);
    CHECK(c.sm.state == STATE_STOP && o.motor_cmd == CMD_STOP, "PC STOP in BALANCING -> STOP");

    core_to_balancing(&c);
    in = upright_input(); in.fb.status = CMD_SET_VAL;
    in.pc_cmd[0] = (PcCommand_t){ PC_CMD_VEL_LIN, 18, 0, 0.2f }; in.pc_cmd_count = 1;
    in.button_pressed = 1;
    o = core_step(&c, &in);
    CHECK(c.sm.state == STATE_STOP && o.motor_cmd == CMD_STOP && c.pc.active, "button in BALANCING -> STOP while the PC drives");
    in.pc_cmd_count = 0; in.button_pressed = 0; in.fb.status = CMD_STOP;
    core_step(&c, &in);
    CHECK(c.sm.state == STATE_STANDBY && !c.pc.active, "STOP ack -> robotCoreReset() -> PC timeout disarmed (16.10)");
}


/* yaw error > 0 -> right wheel gets more current; the mean (pitch) is unchanged */
static void test_yaw_loop_direction(void)
{
    static RobotCore_t c;
    RobotParams_t p; robotParamsDefault(&p);
    p.cascade.yaw.kp = 1.0f;
    p.cascade.yaw.ki = 0.0f;   // pure P: the check below must not depend on the default gains
    p.cascade.yaw.kd = 0.0f;
    robotCoreInit(&c, &p);
    c.ctrl.observed_state.yaw = 0.0f;
    c.ctrl.target_state.target_yaw = 0.2f;
    c.ctrl.target_state.target_position = c.ctrl.observed_state.position;
    float l = 0.0f, r = 0.0f;
    controlRun(&c.ctrl, CONTROL_DT, &l, &r);
    CHECK(r > l, "target_yaw > yaw -> out_r > out_l, l=%f r=%f", l, r);
    CHECK(NEAR(0.5f * (l + r), c.ctrl.debug.pitch_output, 1e-6f), "mean = pitch output");
    CHECK(NEAR(c.ctrl.debug.yaw_output, 0.2f, 1e-6f), "yaw_output = Kp * error");
}

static void test_api_basics(void)
{
    CHECK(ctrl_api_version() == CTRL_API_VERSION, "version");
    CHECK(ctrl_create(NULL) == NULL, "NULL params");
    ctrl_destroy(NULL);                              /* must not crash */
}

static void test_cascade_first_step_after_reset(void)
{
    CtrlCascadeParams p = cascade_params();
    CtrlHandle *h = ctrl_create(&p);
    CtrlInput in = { .pitch = 1.0f };
    CtrlOutput o;
    ctrl_reset(h, &in);
    ctrl_step(h, &in, 0.005f, &o);
    /* 1 deg of tilt: Kp*(0-1) = -0.8 already in the first step (no time gate) */
    CHECK(NEAR(o.out_l, -0.8f, 1e-5f) && o.out_l == o.out_r, "out=%f/%f", o.out_l, o.out_r);
    ctrl_destroy(h);
}

static void test_cascade_independent_of_wall_clock(void)
{
    /* 200 calls in a tight loop: the old HAL_GetTick() gate skipped almost all of them.
       Now the integral has to grow by exactly N*dt*error, whatever the wall-clock time. */
    CtrlCascadeParams p = cascade_params();
    CtrlHandle *h = ctrl_create(&p);
    CtrlInput in = { .velocity = -0.1f };            /* velocity error = +1 */
    CtrlOutput o;
    ctrl_reset(h, &in);
    for (int i = 0; i < 200; i++) ctrl_step(h, &in, 0.005f, &o);
    CHECK(NEAR(o.i_velocity, 0.5f * 1.0f * 0.1f, 1e-4f), "i_velocity=%f", o.i_velocity);
    ctrl_destroy(h);
}

/* ---- velocity integral gate ---- */
static void test_velocity_integral_gate(void)
{
    CtrlCascadeParams p = cascade_params();  /* vel_i_gate = 0: no gate */
    CtrlInput fast = { .velocity = -0.4f };  /* a push, not an offset; pitch loop 2.0 A, not saturated */
    CtrlOutput o;
    CtrlHandle *h = ctrl_create(&p);
    ctrl_reset(h, &fast);
    for (int i = 0; i < 100; i++) ctrl_step(h, &fast, 0.005f, &o);
    CHECK(NEAR(o.i_velocity, 0.5f * 0.4f * 0.5f, 1e-3f), "no gate: integral grows, i_velocity=%f", o.i_velocity);
    ctrl_destroy(h);

    p.vel_i_gate = 0.2f;
    h = ctrl_create(&p);
    ctrl_reset(h, &fast);
    for (int i = 0; i < 100; i++) ctrl_step(h, &fast, 0.005f, &o);
    CHECK(NEAR(o.i_velocity, 0.0f, 1e-6f), "gate 0.2, |v| 0.4: integral frozen, i_velocity=%f", o.i_velocity);
    CtrlInput slow = { .velocity = -0.1f };
    ctrl_reset(h, &slow);
    for (int i = 0; i < 100; i++) ctrl_step(h, &slow, 0.005f, &o);
    CHECK(o.i_velocity > 0.01f, "gate 0.2, |v| 0.1: integral grows, i_velocity=%f", o.i_velocity);
    CtrlInput tilted = { .pitch = 30.0f, .velocity = -0.1f };   /* pitch loop saturated */
    ctrl_reset(h, &tilted);
    for (int i = 0; i < 100; i++) ctrl_step(h, &tilted, 0.005f, &o);
    CHECK(NEAR(o.i_velocity, 0.0f, 1e-3f), "saturated pitch: integral frozen, i_velocity=%f", o.i_velocity);
    ctrl_destroy(h);
}


static void test_cascade_deterministic_and_dt_scaling(void)
{
    CtrlCascadeParams p = cascade_params();
    CtrlHandle *a = ctrl_create(&p), *b = ctrl_create(&p), *c = ctrl_create(&p);
    CtrlInput in = { .pitch = 0.5f, .pitch_rate = 3.0f, .position = 0.1f, .velocity = -0.2f };
    CtrlOutput oa, ob, oc;
    ctrl_reset(a, &in); ctrl_reset(b, &in); ctrl_reset(c, &in);
    for (int i = 0; i < 100; i++) {
        ctrl_step(a, &in, 0.005f, &oa);
        ctrl_step(b, &in, 0.005f, &ob);
        ctrl_step(c, &in, 0.0025f, &oc);      /* half dt -> slower integral */
    }
    CHECK(oa.out_l == ob.out_l && oa.i_velocity == ob.i_velocity, "same inputs -> same outputs");
    CHECK(oc.i_velocity < oa.i_velocity, "dt scales the integral: %f vs %f", oc.i_velocity, oa.i_velocity);
    ctrl_destroy(a); ctrl_destroy(b); ctrl_destroy(c);
}

static void test_cascade_reset_zeroes_state(void)
{
    CtrlCascadeParams p = cascade_params();
    CtrlHandle *h = ctrl_create(&p);
    CtrlInput in = { .velocity = -0.1f };
    CtrlOutput o;
    for (int i = 0; i < 100; i++) ctrl_step(h, &in, 0.005f, &o);
    CHECK(o.i_velocity > 0.01f, "integral has grown");
    CtrlInput at = { .position = 2.0f };
    ctrl_reset(h, &at);
    ctrl_step(h, &at, 0.005f, &o);
    CHECK(NEAR(o.i_velocity, 0.0f, 1e-6f) && NEAR(o.position_output, 0.0f, 1e-6f),
          "after reset target_position = position -> no jerk, vel_out=%f", o.position_output);
    ctrl_destroy(h);
}

int main(void)
{
    test_p_only();
    test_d_on_rate_sign();
    test_output_saturation();
    test_integrator_accumulates();
    test_antiwindup_recovers_immediately();
    test_dt_nonpositive_is_noop();
    test_reset();
    test_step_response_p();
    test_integral_removes_steady_state_error();
    test_api_basics();
    test_params_default_from_firmware();
    test_odometry_straight_and_turn();
    test_odometry_removes_body_rotation();
    test_robot_cmd_table();
    test_core_full_e3();
    test_crc8_check_value();
    test_telemetry_pack_layout_and_checksum();
    test_core_handshake_and_fall();
    test_core_errors();
    test_core_saturation();
    test_core_pc_timeout();
    test_core_timers_reset_on_state_entry();
    test_yaw_params_and_target();
    test_yaw_loop_direction();
    test_cascade_first_step_after_reset();
    test_cascade_independent_of_wall_clock();
    test_velocity_integral_gate();
    test_cascade_deterministic_and_dt_scaling();
    test_cascade_reset_zeroes_state();

    printf("%d/%d checks OK%s\n", g_checks - g_fail, g_checks, g_fail ? "  <-- FAILURES" : "");
    return g_fail ? 1 : 0;
}
