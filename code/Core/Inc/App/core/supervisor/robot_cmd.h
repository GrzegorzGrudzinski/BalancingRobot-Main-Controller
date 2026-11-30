/*
    robot_cmd.h

    Commands of the robot, independent of where they come from. The sources are
    translated here, inside the core, so the SiL and the simulator run the same logic as the robot:
      button (meaning depends on the state) -> START / STOP / CLEAR_FAULT
      PC frame (by type)                    -> any command
*/
#ifndef ROBOT_CMD_H_
#define ROBOT_CMD_H_

#include <stdint.h>
#include "pc_command.h"  // PcCommand_t
#include "robot_sm.h"    // RobotState_t

typedef enum {
    RCMD_SRC_BUTTON = 0,
    RCMD_SRC_PC     = 1,  // USB 
    // TODO wireless, etc.
} RobotCmdSource_t;

typedef enum {
    RCMD_START = 1,      // id = RobotMode_t; accepted only in STANDBY
    RCMD_STOP,           // controlled stop, motors off -> STANDBY; in CONNECT / INIT / BALANCING
    RCMD_CLEAR_FAULT,    // ERROR -> CLR_FLT to the ESP -> STANDBY
    // motion: setpoints, accepted only in BALANCING after the first frame with wheel data
    RCMD_HALT,           // stop moving, keep balancing: target = measured position, v = w = 0
    RCMD_SET_TARGET,     // id = PcTargetId_t, value
    RCMD_VEL_LIN,        // value = v [m/s]
    RCMD_VEL_ANG,        // value = w [rad/s]
    RCMD_HEARTBEAT,      // keeps the PC timeout alive
    // settings
    RCMD_SET_PARAM,      // id = CtrlParamId_t, value; any state
} RobotCmdType_t;

typedef enum {
    ROBOT_MODE_NORMAL = 0, // balancing and driving; other values reserved for test modes
} RobotMode_t;

typedef struct {
    uint8_t src;    // RobotCmdSource_t
    uint8_t type;   // RobotCmdType_t
    uint8_t id;     // START: RobotMode_t, SET_TARGET: PcTargetId_t, SET_PARAM: CtrlParamId_t
    float   value;
} RobotCmd_t;

#define RCMD_OK  1
#define RCMD_ERR 0

uint8_t robotCmdFromButton(RobotState_t state, RobotCmd_t *cmd); // 1 = the press means something in this state
uint8_t robotCmdFromPc(const PcCommand_t *pc, RobotCmd_t *cmd);  // 1 = known frame type

#endif /* ROBOT_CMD_H_ */
