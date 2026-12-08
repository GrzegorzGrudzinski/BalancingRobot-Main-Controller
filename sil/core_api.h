/*
    core_api.h

    Flat C facade over the whole robot core (robotCoreStep()), for Python ctypes (SiL).
    PC only (uses malloc): do NOT add it to the firmware CMakeLists.

    Why flat structs: CoreInput_t holds FeedbackPacket_t, which is packed; ctypes mirrors packed
    nested structs badly. Here every field is 4 bytes, so a ctypes.Structure matches 1:1, and
    core_struct_sizes() lets Python check that at load time.

    Typical use, one core_step() per control period (5 ms):
      h = core_create(NULL);                 // firmware defaults
      core_pc_command(h, type, id, value)    // queued for the next core_step()
      core_step(h, &in, &out);
      core_pack_telemetry(h, buf);           // the same frame as the robot sends (sizeof(TelemetryPacket_t))
*/
#ifndef CORE_API_H_
#define CORE_API_H_

#include <stdint.h>
#include "robot_params.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
  #define CORE_API __declspec(dllexport)
#else
  #define CORE_API __attribute__((visibility("default")))
#endif

#define CORE_API_VERSION 1

typedef struct {
    float   pitch;                    /* [deg] pitch angle, estimated by the caller (on the robot: Kalman in mpu6050.c, offset removed) */
    float   ax, ay, az;               /* [g] sensor frame, as MPU6050_Read_All() (sensor upside down: az ~ -1); telemetry only */
    float   gx, gy, gz;               /* [deg/s] gx = pitch rate, gz = yaw rate (signs as the firmware reads them) */
    int32_t imu_ok;                   /* 1 = read ok */
    int32_t fb_status, fb_error;      /* CMD_xx and error_states_t from the ESP */
    int32_t fb_rx_seq, fb_tx_seq;
    float   left_pos, right_pos;      /* [rad] forward-positive, as the ESP sends */
    float   left_vel, right_vel;      /* [rad/s] low-passed on the ESP */
    float   left_A, right_A;          /* [A] commanded current */
    int32_t fb_age_us, rtt_us, cmd_seq;
    int32_t button;                   /* 1 = pressed in this cycle */
    int32_t time_ms;                  /* telemetry timestamp */
} CoreApiInput;

typedef struct {
    int32_t send_motor_cmd, motor_cmd;   /* at most one command for the ESP */
    float   value1, value2;              /* [A] for CMD_SET_VAL */
    int32_t state;                       /* RobotState_t */
    float   pitch, pitch_rate, position, velocity, yaw;   /* observed state */
    float   target_position, out_l, out_r;
    float   pitch_setpoint, i_velocity;
} CoreApiOutput;

typedef struct CoreHandle CoreHandle;

CORE_API int         core_api_version(void);
CORE_API void        core_params_default(RobotParams_t *out);
CORE_API CoreHandle *core_create(const RobotParams_t *params);                          /* params NULL = defaults */
CORE_API void        core_destroy(CoreHandle *h);
/* Replay only (replay_log.py): put the core in BALANCING, waiting for the first SET_VAL frame (target_sync),
   as right after CMD_START. Logs without the button bit cannot replay the start itself. */
CORE_API void        core_replay_enter_balancing(CoreHandle *h);
CORE_API int         core_pc_command(CoreHandle *h, int type, int param_id, float value); /* 0 = queue full */
CORE_API void        core_step(CoreHandle *h, const CoreApiInput *in, CoreApiOutput *out);
CORE_API void        core_pack_telemetry(const CoreHandle *h, uint8_t *buf);              /* buf: sizeof(TelemetryPacket_t) */
CORE_API void        core_struct_sizes(int *input, int *output, int *params, int *telemetry);

#ifdef __cplusplus
}
#endif
#endif /* CORE_API_H_ */
