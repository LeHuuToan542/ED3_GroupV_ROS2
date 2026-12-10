#ifndef MY_IMU_H // Include guard to prevent multiple inclusions of this header file
#define MY_IMU_H

extern double quat[4]; // X, Y, Z, W
extern double gyr[3];  // X, Y, Z in rad/s
extern double acc[3];  // X, Y, Z in m/s², including gravity

void IMUBegin(int sda, int scl);
void IMUGetData();

#endif
