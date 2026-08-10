#ifndef __IMU_H__
#define __IMU_H__

/* Mahony 四元数姿态解算接口。 */
#include "sys.h"

void IMUupdate(float gx, float gy, float gz, float ax, float ay, float az, float dt_s);

extern float q0, q1, q2, q3;

#endif
