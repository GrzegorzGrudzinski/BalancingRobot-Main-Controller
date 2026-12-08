/*
    robot_core.h

    robot_app.c reads the inputs (IMU, UART snapshot, button, PC frames), calls robotCoreStep()
    and sends at most one command to the ESP.
*/
#ifndef ROBOT_CORE_H_
#define ROBOT_CORE_H_

#include <stdint.h>
#include "robot_params.h"
#include "robot_sm.h"
#include "control.h"
#include "controllers_config.h" // CtrlData_t
#include "imu_types.h"
#include "wheel_odometry.h"
#include "motor_frames.h"
#include "telemetry_pack.h"
#include "pc_command.h"
#include "robot_cmd.h" // SmRequests_t

// All PC frames that pcCommandBeginCycle() lets through in one cycle: (256 - 1) B / 9 B = 28,3 = 28
#define CORE_PC_CMDS_MAX 28

typedef struct {
    uint32_t         time_ms;      // telemetry timestamp only
    float            pitch;        // [deg] pitch angle estimated outside the core (IMU_GetPitchAngle(), offset removed)
    IMU_Sample_t     imu;          // last sample (stale if imu_ok == 0); gx = pitch rate, gz = yaw rate
    uint8_t          imu_ok;       // 1 = IMU_Update() returned 0 in this cycle
    FeedbackPacket_t fb;           // snapshot of the last ESP frame
    MotorLinkInfo_t  link;         // cmd_seq, fb_age_us, rtt_us
    uint8_t          button_pressed;
    PcCommand_t      pc_cmd[CORE_PC_CMDS_MAX];
    uint8_t          pc_cmd_count;
} CoreInput_t;

typedef struct {
    uint8_t send_motor_cmd;        // 1 = send exactly one command to the ESP in this cycle
    uint8_t motor_cmd;             // CMD_xx
    float   value1, value2;        // [A] for CMD_SET_VAL, else 0
} CoreOutput_t;

// PC link supervision
typedef struct {
    uint16_t rx_age;    // control cycles since the last valid PC frame
    uint8_t  active;    // 1 = the PC sent a motion frame since the last robotCoreReset() -> timeout armed
    uint8_t  ack_seq;   // seq of the last valid PC frame, echoed in the telemetry
} PcLink_t;

typedef struct {
    RobotParams_t   params;
    WheelOdometry_t odometry;
    Controller_t    ctrl;          // observed_state, target_state, debug
    CtrlData_t      ctrl_data;     // data of the built-in controller (was static in controllers_config.c)
    RobotSm_t       sm;
    PcLink_t        pc;            // PC link: frame age, timeout armed, last seq (16.10)

    float           out_l, out_r;  // [A] last motor command (also in telemetry)
} RobotCore_t;

void robotCoreInit(RobotCore_t *c, const RobotParams_t *p);  // STANDBY, controller ready
void robotCoreStep(RobotCore_t *c, const CoreInput_t *in, CoreOutput_t *out);
void robotCoreReset(RobotCore_t *c);   // PIDs, targets, PC timeout disarmed
void robotCorePackTelemetry(const RobotCore_t *c, const CoreInput_t *in, TelemetryPacket_t *pkt);

// state machine, robot_sm.c (called by robotCoreStep())
void robotSmStep(RobotCore_t *c, const CoreInput_t *in, const SmRequests_t *req, CoreOutput_t *out);

#endif /* ROBOT_CORE_H_ */
