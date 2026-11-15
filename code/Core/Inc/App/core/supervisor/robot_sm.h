/*
    robot_sm.h

    Robot state machine
*/
#ifndef ROBOT_SM_H_
#define ROBOT_SM_H_

#include <stdint.h>

typedef enum {
    STATE_STANDBY,
    STATE_CONNECT,
    STATE_INIT,
    STATE_BALANCING,
    STATE_FALLEN,
    STATE_ERROR,
    STATE_STOP
} RobotState_t;

typedef struct {
    RobotState_t state;
    uint16_t init_timer;       // CONNECT: cycles with HELLO_MOTOR before HELLO_MASTER
    uint16_t idle_timer;       // INIT: CMD_INIT every 20 ms
    uint16_t upright_timer;    // INIT: cycles upright before the start
    uint16_t stop_timer;       // STOP/FALLEN: cycles waiting for the STOP ack
    uint16_t err_timer;        // ERROR: resend period of STOP / CLR_FLT
    uint8_t  clear_requested;  // ERROR: button pressed -> CLR_FLT until acked
    uint16_t hello_tx_seq;     // ESP tx_seq when HELLO_MASTER was sent (newer HELLO = ESP still in CONNECT)
    uint8_t  imu_err_streak;   // IMU errors in a row
    uint16_t sat_timer;        // BALANCING: cycles with the output saturated in the same direction
    int8_t   sat_dir;          // +1 / -1 / 0 in the last cycle
    uint8_t  target_sync;      // 1 = target_position not yet taken from a frame with wheel data
    uint16_t pc_rx_age;        // control cycles since the last valid PC frame
    uint8_t  pc_active;        // 1 = the PC sent a frame in this BALANCING run -> timeout armed
} RobotSm_t;

#endif /* ROBOT_SM_H_ */
