/*
  robot_app.c

  Glue between the hardware and the core: reads the inputs, runs one robotCoreStep(),
  sends at most one command to the ESP and packs the telemetry.
*/

#include "robot_app.h"
#include "hardware_config.h"
#include "robot_params.h"

#include "robot_core.h"
#include "imu_handler.h"
#include "button.h"
#include "dualFOC_communication.h"
#include "pc_command.h"
#include "pc_telemetry.h"
#include "diag_counters.h"
#include "diag_dwt.h"

#include <stdint.h>

extern UART_HandleTypeDef MOT1_UART;
extern volatile uint8_t loop_flag;

static RobotParams_t params;    // gains, limits, timings (robotParamsDefault())
static RobotCore_t core;        // everything the robot logic keeps between cycles
static TelemetryPacket_t telemetry_packet;

void RobotInit() {
    IMU_Init();                       // sensor, filter warm-up, angle offset
    robotParamsDefault(&params);
    robotCoreInit(&core, &params);

    diagInit();  // DWT cycle counter (time base in microseconds)
    diagResetCounters();
}

// Inputs of one cycle: ESP snapshot, IMU, button, PC frames received before this cycle
static void readInputs(CoreInput_t *in) {
    MotorFeedbackSnapshot(&in->fb, &in->link);
    in->imu_ok = (IMU_Update() == 0);
    in->pitch  = IMU_GetPitchAngle();     // Kalman in mpu6050.c, offset removed (stale on an IMU error)
    IMU_GetSample(&in->imu);
    in->button_pressed = ButtonIsPressed();

    uint8_t n = 0;
    pcCommandBeginCycle(); // only bytes received before this cycle (<= 255 B -> <= CORE_PC_CMDS_MAX frames)
    while (n < CORE_PC_CMDS_MAX && pcCommandPoll(&in->pc_cmd[n])) n++;
    in->pc_cmd_count = n;

    in->time_ms = HAL_GetTick();
}

TelemetryPacket_t* RobotUpdate() {
    if (!loop_flag) return NULL; // no new cycle -> nothing to send
    loop_flag = 0;

    CoreInput_t in;
    CoreOutput_t out;
    readInputs(&in);
    robotCoreStep(&core, &in, &out);
    if (out.send_motor_cmd) {
      send_motor_command(&MOT1_UART, out.motor_cmd, out.value1, out.value2);
    }
    ButtonClear(); // clear button memory

    robotCorePackTelemetry(&core, &in, &telemetry_packet);
    return &telemetry_packet;
}
