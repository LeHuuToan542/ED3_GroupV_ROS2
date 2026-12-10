#include "MyIMU.h"

#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>

double quat[4] = {NAN, NAN, NAN, NAN};
double gyr[3] = {NAN, NAN, NAN};
double acc[3] = {NAN, NAN, NAN};

namespace
{
constexpr uint8_t chipIdRegister = 0x00;
constexpr uint8_t bno055Id = 0xA0;
constexpr uint8_t pageRegister = 0x07;
constexpr uint8_t accelRegister = 0x08;
constexpr uint8_t gyroRegister = 0x14;
constexpr uint8_t quaternionRegister = 0x20;
constexpr uint8_t unitRegister = 0x3B;
constexpr uint8_t modeRegister = 0x3D;
constexpr uint8_t powerRegister = 0x3E;
constexpr uint8_t configMode = 0x00;
constexpr uint8_t ndofMode = 0x0C;
constexpr uint8_t normalPower = 0x00;
constexpr uint8_t outputUnits = 0x80; // Android orientation, degrees/s, and m/s².
constexpr size_t sampleSize = quaternionRegister + 8 - accelRegister;
constexpr uint32_t sampleIntervalUs = 10000;
constexpr uint32_t retryIntervalMs = 1000;

bool busReady = false;
uint8_t address = 0;
uint32_t lastPollUs = 0;
uint32_t lastCommunicationMs = 0;

bool readRegisters(uint8_t reg, uint8_t *data, size_t size)
{
    Wire.beginTransmission(address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, size) != size)
        return false;

    for (size_t i = 0; i < size; ++i)
        data[i] = Wire.read();
    return true;
}

bool writeRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool configureSensor()
{
    if (!writeRegister(pageRegister, 0) || !writeRegister(modeRegister, configMode))
        return false;
    delay(20); // Allow the sensor to enter configuration mode.

    if (!writeRegister(powerRegister, normalPower))
        return false;
    delay(10);

    return writeRegister(unitRegister, outputUnits) && writeRegister(modeRegister, ndofMode);
}

void detectSensor()
{
    for (const uint8_t candidate : {0x28, 0x29})
    {
        address = candidate;
        uint8_t id = 0;
        if (!readRegisters(chipIdRegister, &id, 1) || id != bno055Id)
            continue;

        if (configureSensor())
        {
            lastPollUs = micros();
            Serial.printf("IMU 0x%02X: BNO055 configured in NDOF mode\n", address);
            return;
        }
        Serial.printf("IMU 0x%02X: BNO055 configuration failed\n", address);
    }

    address = 0;
    Serial.println("IMU: BNO055 unavailable at 0x28 and 0x29");
}

int16_t signedWord(const uint8_t *bytes)
{
    return static_cast<int16_t>(uint16_t(bytes[0]) | (uint16_t(bytes[1]) << 8));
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
    lastCommunicationMs = millis();
}

void IMUGetData()
{
    if (!busReady)
        return;

    if (address == 0)
    {
        if (millis() - lastCommunicationMs >= retryIntervalMs)
        {
            detectSensor();
            lastCommunicationMs = millis();
        }
        return;
    }

    const uint32_t now = micros();
    if (now - lastPollUs < sampleIntervalUs)
        return;
    lastPollUs = now;

    uint8_t data[sampleSize];
    if (!readRegisters(accelRegister, data, sizeof(data)))
    {
        Serial.printf("IMU 0x%02X: BNO055 sample read failed\n", address);
        clearSample();
        address = 0;
        lastCommunicationMs = millis();
        return;
    }

    const uint8_t *quaternion = data + (quaternionRegister - accelRegister);
    const int16_t w = signedWord(quaternion);
    const int16_t x = signedWord(quaternion + 2);
    const int16_t y = signedWord(quaternion + 4);
    const int16_t z = signedWord(quaternion + 6);
    if (w == 0 && x == 0 && y == 0 && z == 0)
    {
        // Fusion output can be zero while the sensor starts or after a reset.
        clearSample();
        if (millis() - lastCommunicationMs >= retryIntervalMs)
            address = 0;
        return;
    }

    constexpr double quaternionScale = 1.0 / 16384.0;
    quat[0] = x * quaternionScale;
    quat[1] = y * quaternionScale;
    quat[2] = z * quaternionScale;
    quat[3] = w * quaternionScale;

    const uint8_t *gyro = data + (gyroRegister - accelRegister);
    constexpr double gyroScale = DEG_TO_RAD / 16.0;
    for (size_t axis = 0; axis < 3; ++axis)
    {
        gyr[axis] = signedWord(gyro + 2 * axis) * gyroScale;
        acc[axis] = signedWord(data + 2 * axis) / 100.0;
    }
    lastCommunicationMs = millis();
}
