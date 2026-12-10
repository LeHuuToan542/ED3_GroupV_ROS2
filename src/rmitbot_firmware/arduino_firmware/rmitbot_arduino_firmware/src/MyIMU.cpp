#include "MyIMU.h"

#include <Arduino.h>
#include <ICM_20948.h>
#include <Wire.h>
#include <driver/gpio.h>

double quat[4] = {NAN, NAN, NAN, NAN};
double gyr[3] = {NAN, NAN, NAN};
double acc[3] = {NAN, NAN, NAN};

namespace
{
constexpr uint32_t retryIntervalMs = 1000;
constexpr double gyroScale = DEG_TO_RAD / 16.4; // DMP configures a ±2000 deg/s gyro range.
constexpr double accelScale = 9.80665 / 8192.0; // DMP configures a ±4 g accelerometer range.

ICM_20948_I2C imu;
bool busReady = false;
bool imuReady = false;
uint32_t lastCommunicationMs = 0;
double gyroBias[3] = {};

bool configureDmp()
{
    return imu.initializeDMP() == ICM_20948_Stat_Ok &&
           imu.enableDMPSensor(INV_ICM20948_SENSOR_GAME_ROTATION_VECTOR) == ICM_20948_Stat_Ok &&
           imu.enableDMPSensor(INV_ICM20948_SENSOR_RAW_GYROSCOPE) == ICM_20948_Stat_Ok &&
           imu.enableDMPSensor(INV_ICM20948_SENSOR_RAW_ACCELEROMETER) == ICM_20948_Stat_Ok &&
           imu.setDMPODRrate(DMP_ODR_Reg_Quat6, 0) == ICM_20948_Stat_Ok &&
           imu.setDMPODRrate(DMP_ODR_Reg_Gyro, 0) == ICM_20948_Stat_Ok &&
           imu.setDMPODRrate(DMP_ODR_Reg_Accel, 0) == ICM_20948_Stat_Ok &&
           imu.enableFIFO() == ICM_20948_Stat_Ok &&
           imu.enableDMP() == ICM_20948_Stat_Ok &&
           imu.resetDMP() == ICM_20948_Stat_Ok &&
           imu.resetFIFO() == ICM_20948_Stat_Ok;
}

void detectSensor()
{
    for (const bool ad0 : {false, true})
    {
        if (imu.begin(Wire, ad0) != ICM_20948_Stat_Ok)
            continue;

        const unsigned int address = ad0 ? 0x69 : 0x68;
        if (configureDmp())
        {
            imuReady = true;
            Serial.printf("IMU 0x%02X: ICM-20948 DMP configured\n", address);
            return;
        }
        Serial.printf("IMU 0x%02X: ICM-20948 DMP configuration failed\n", address);
    }
}

bool readSample(icm_20948_DMP_data_t &data)
{
    const auto status = imu.readDMPdataFromFIFO(&data);
    return status == ICM_20948_Stat_Ok || status == ICM_20948_Stat_FIFOMoreDataAvail;
}

void calibrateGyro()
{
    // Allow the DMP to settle, then average the valid gyro samples at startup.
    delay(500);
    double sum[3] = {};
    unsigned int samples = 0;
    for (unsigned int i = 0; i < 100; ++i)
    {
        icm_20948_DMP_data_t data;
        if (readSample(data) && (data.header & DMP_header_bitmap_Gyro))
        {
            sum[0] += data.Raw_Gyro.Data.X;
            sum[1] += data.Raw_Gyro.Data.Y;
            sum[2] += data.Raw_Gyro.Data.Z;
            ++samples;
        }
        delay(5);
    }

    if (samples > 0)
        for (size_t axis = 0; axis < 3; ++axis)
            gyroBias[axis] = sum[axis] * gyroScale / samples;
}

void clearSample()
{
    for (double &value : quat)
        value = NAN;
    for (double &value : gyr)
        value = NAN;
    for (double &value : acc)
        value = NAN;
}
}

void IMUBegin(int sda, int scl)
{
    busReady = Wire.begin(sda, scl, 100000);
    if (!busReady)
    {
        Serial.printf("IMU: I2C setup failed (SDA GPIO%d, SCL GPIO%d)\n", sda, scl);
        return;
    }

    gpio_set_pull_mode(static_cast<gpio_num_t>(sda), GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(static_cast<gpio_num_t>(scl), GPIO_PULLUP_ONLY);
    Wire.setTimeOut(20);
    detectSensor();
    if (imuReady)
        calibrateGyro();
    else
        Serial.println("IMU: ICM-20948 unavailable at 0x68 and 0x69");
    lastCommunicationMs = millis();
}

void IMUGetData()
{
    if (!busReady)
        return;

    if (!imuReady)
    {
        if (millis() - lastCommunicationMs >= retryIntervalMs)
        {
            detectSensor();
            lastCommunicationMs = millis();
        }
        return;
    }

    icm_20948_DMP_data_t data;
    if (!readSample(data))
    {
        if (millis() - lastCommunicationMs >= retryIntervalMs)
        {
            clearSample();
            imuReady = false;
            lastCommunicationMs = millis();
        }
        return;
    }
    lastCommunicationMs = millis();

    if (data.header & DMP_header_bitmap_Quat6)
    {
        constexpr double quatScale = 1.0 / 1073741824.0; // Q30 fixed point.
        const double x = data.Quat6.Data.Q1 * quatScale;
        const double y = data.Quat6.Data.Q2 * quatScale;
        const double z = data.Quat6.Data.Q3 * quatScale;
        const double w = sqrt(fmax(0.0, 1.0 - (x * x + y * y + z * z)));
        const double norm = sqrt(x * x + y * y + z * z + w * w);
        quat[0] = x / norm;
        quat[1] = y / norm;
        quat[2] = z / norm;
        quat[3] = w / norm;
    }

    if (data.header & DMP_header_bitmap_Gyro)
    {
        gyr[0] = data.Raw_Gyro.Data.X * gyroScale - gyroBias[0];
        gyr[1] = data.Raw_Gyro.Data.Y * gyroScale - gyroBias[1];
        gyr[2] = data.Raw_Gyro.Data.Z * gyroScale - gyroBias[2];
    }

    if (data.header & DMP_header_bitmap_Accel)
    {
        acc[0] = data.Raw_Accel.Data.X * accelScale;
        acc[1] = data.Raw_Accel.Data.Y * accelScale;
        acc[2] = data.Raw_Accel.Data.Z * accelScale;
    }
}
