/*
    imu_types.h
*/
#ifndef IMU_TYPES_H_
#define IMU_TYPES_H_

// acceleration in g, angular speed in deg/s
typedef struct {
    float ax, ay, az;
    float gx, gy, gz;
} IMU_Sample_t;

#endif /* IMU_TYPES_H_ */
