#ifndef IMU_HANDLER_H
#define IMU_HANDLER_H

#include "main.h"
#include "hardware_config.h"
#include "robot_config.h"
#include "mpu6050.h"
#include "imu_types.h" // IMU_Sample_t

void  IMU_Init();
// void  IMU_Update(void);
uint8_t IMU_Update(void);             // 0 = ok, 1 = I2C error
void  IMU_GetSample(IMU_Sample_t *s); // last sensor reading

float IMU_GetPitchAngle(void);
float IMU_GetPitchRate(void);
float IMU_GetYawRate(void);

#endif