#ifndef ROBOT_CONFIG_H_
#define ROBOT_CONFIG_H_

/*

*/

// 
#define WHEEL_RADIUS  0.055f  //
#define ROBOT_WIDTH   0.200f  // .200 wheel-wheel; 0.160 frame
#define ROBOT_HEIGHT  0.205f  // .205 floor to top; wheels center to the top: 0.155f

#define LOOP_TIME   5  // 5 ms / 200 Hz
#define ONE_SEC     ( 1000 / LOOP_TIME ) // 

// PC telemetry (from control loop)(200 Hz). 1 = every cycle, 2 = 100 Hz, 4 = 50 Hz...
#define TELEMETRY_DECIMATION 1
#define PC_TIMEOUT   ( (3*ONE_SEC)/10 ) // 300 ms without a valid PC frame -> stop (after the PC took over)


#define MOTOR_FB_TIMEOUT  (10*LOOP_TIME*1000) // 50000 -> ~10 cycles
#define STOP_ACK_TIMEOUT  ( ONE_SEC/10 ) // 100 ms for acknowledging STOP cmd

#define CALIB_WARMUP_TIME ( ONE_SEC*3 )
#define CALIB_TIME         ONE_SEC

#define IMU_ANGLE_OFFSET 0.0f

#define START_ANGLE   3.0f          // [deg] max pitch during start
#define UPRIGHT_TIME  ( ONE_SEC/5 ) // 200 ms vertical before start


//======================
//  Control settings
//======================
#define CTRL_TYPE_PID          0
#define CTRL_TYPE_CASCADE_PID  1
#define CONTROLLER             CTRL_TYPE_CASCADE_PID

#define CONTROL_DT (LOOP_TIME * 0.001f) // diff time in s (time change triggered with timer interrupt)

#define TARGET_ANGLE  0.0f
#define MAX_ANGLE     25.0f// [deg]  
#define MAX_VELOCITY  4.0f // [m/s] faster only with the wheels in the air (or runaway) -> ERROR
#define MAX_POS_STEP  0.5f // [m] max position target (from measured position)
#define MAX_YAW_STEP  0.5f // [rad] max yaw target step (from measured yaw)
#define MAX_CMD_VEL      0.4f // [m/s] max |v| from CMD_VEL_LIN
#define MAX_CMD_YAW_RATE 1.5f // [rad/s] max |w| from CMD_VEL_ANG

#define WHEEL_VEL_LPF_TF 0.05f // [s] must equal MOT_VEL_FILTER on the ESP
//===============================
//  CONTROLLER PARAMETERS
//===============================
  // Position
  #define CASCADE_POS_KP 0.60f // was 0.40f
  #define CASCADE_POS_KI 0.0f
  #define CASCADE_POS_KD 0.0f
  #define CASCADE_POS_MAX_OUT 1.0f  // velocity 
  
  // Velocity
  #define CASCADE_VEL_KP 8.0f  // was 6.0f
  #define CASCADE_VEL_KI 1.00f // was 0.50f
  #define CASCADE_VEL_KD 0.0f // NOT USED
  #define CASCADE_VEL_MAX_OUT 8.0f // angle 
  #define CASCADE_VEL_MAX_I  6.0f  // [deg] velocity integral limit
  #define CASCADE_VEL_I_GATE 0.20f // [m/s] integrate the velocity error only below this wheel speed

  // Pitch Angle
  #define CASCADE_PITCH_KP 1.2f // was 0.80f
  #define CASCADE_PITCH_KI 0.0f
  #define CASCADE_PITCH_KD 0.05f // was 0.04f
  #define CASCADE_PITCH_MAX_OUT 2.5f  // motors max input

  // Yaw Angle
  #define CASCADE_YAW_KP 1.0f // 0.1f
  #define CASCADE_YAW_KI 0.1f
  #define CASCADE_YAW_KD 0.0f
  #define CASCADE_YAW_MAX_OUT 0.5f // [A] PITCH_MAX_OUT + YAW_MAX_OUT must stay <= MOT_LIMIT (3.0 A, ESP config.h) so the ESP never clips pitch
  _Static_assert(CASCADE_PITCH_MAX_OUT + CASCADE_YAW_MAX_OUT <= 3.0f, "pitch + yaw over the ESP MOT_LIMIT");

  #define PID_KP  0.5f
  #define PID_KI  0.0f
  #define PID_KD  0.0f
  
  #define PID_MAX_OUT 1.0f
  #define PID_MAX_I ( 0.3f * PID_MAX_OUT )


// Saturation supervisor
#define SAT_CURRENT   2.5f        // [A] mean motor command at or above this level counts as saturated
#define SAT_TIMEOUT   (ONE_SEC/2) // 0.5 s of output saturated in one direction -> robot lifted or falling


//======================
//  OTHER
//======================
#define IMU_ERR_LIMIT 3 // 3 following I2C errors (15 ms) -> STOP
#define DEG_TO_RAD 0.0174533f


#endif /* ROBOT_CONFIG_H_ */
